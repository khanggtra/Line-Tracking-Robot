#include "camera_service.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stddef.h>

typedef struct {
    bool lamp_pending;
    bool lamp_on;
    bool default_pending;
    int16_t default_angle;
    bool turn_pending;
    int16_t turn_angle;
    uint32_t turn_id;
    esp_err_t turn_result;
} CameraCommands_t;

static portMUX_TYPE camera_mux = portMUX_INITIALIZER_UNLOCKED;
static CameraServiceSnapshot_t snapshot;
static CameraCommands_t commands;
static TaskHandle_t camera_task;
static bool track_intersections;
static bool read_intersections_next;
static int64_t retry_initialization_us;

void CameraService_Init(void)
{
    snapshot = (CameraServiceSnapshot_t){
        .lamp_state = -1, .frame_status = ESP_ERR_NOT_FINISHED,
        .intersection_status = ESP_ERR_NOT_FINISHED
    };
    commands = (CameraCommands_t){0};
    track_intersections = true;
    read_intersections_next = false;
    retry_initialization_us = 0;
}

void CameraService_GetSnapshot(CameraServiceSnapshot_t *output)
{
    if (output == NULL) return;
    portENTER_CRITICAL(&camera_mux);
    *output = snapshot;
    portEXIT_CRITICAL(&camera_mux);
}

void CameraService_SetIntersectionTracking(bool enabled)
{
    portENTER_CRITICAL(&camera_mux);
    track_intersections = enabled;
    portEXIT_CRITICAL(&camera_mux);
}

esp_err_t CameraService_RequestLamp(bool on)
{
    portENTER_CRITICAL(&camera_mux);
    commands.lamp_on = on;
    commands.lamp_pending = true;
    portEXIT_CRITICAL(&camera_mux);
    return ESP_OK;
}

esp_err_t CameraService_RequestDefaultTurn(int16_t angle)
{
    if (angle < -180 || angle > 180) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&camera_mux);
    commands.default_angle = angle;
    commands.default_pending = true;
    portEXIT_CRITICAL(&camera_mux);
    return ESP_OK;
}

esp_err_t CameraService_RequestNextTurn(int16_t angle, uint32_t *request_id)
{
    if (request_id == NULL || angle < -180 || angle > 180) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&camera_mux);
    if (++commands.turn_id == 0) ++commands.turn_id;
    commands.turn_angle = angle;
    commands.turn_pending = true;
    commands.turn_result = ESP_ERR_NOT_FINISHED;
    *request_id = commands.turn_id;
    portEXIT_CRITICAL(&camera_mux);
    return ESP_OK;
}

esp_err_t CameraService_GetNextTurnResult(uint32_t request_id)
{
    portENTER_CRITICAL(&camera_mux);
    const esp_err_t result = request_id != 0 && request_id == commands.turn_id
        ? commands.turn_result : ESP_ERR_INVALID_STATE;
    portEXIT_CRITICAL(&camera_mux);
    return result;
}

void CameraService_CancelNextTurn(uint32_t request_id)
{
    portENTER_CRITICAL(&camera_mux);
    if (request_id != 0 && request_id == commands.turn_id) {
        commands.turn_pending = false;
        if (commands.turn_result == ESP_ERR_NOT_FINISHED) {
            commands.turn_result = ESP_ERR_INVALID_STATE;
        }
    }
    portEXIT_CRITICAL(&camera_mux);
}

void CameraService_Process(void)
{
    if (!snapshot.ready) {
        if (esp_timer_get_time() < retry_initialization_us) return;
        const esp_err_t result = Camera_Init();
        portENTER_CRITICAL(&camera_mux);
        snapshot.ready = result == ESP_OK;
        snapshot.lamp_state = Camera_GetLampState();
        snapshot.frame_status = result;
        portEXIT_CRITICAL(&camera_mux);
        if (result != ESP_OK) {
            retry_initialization_us = esp_timer_get_time() + 500000LL;
            return;
        }
    }

    CameraCommands_t pending;
    bool intersections_enabled;
    portENTER_CRITICAL(&camera_mux);
    pending = commands;
    commands.default_pending = false;
    commands.turn_pending = false;
    commands.lamp_pending = false;
    intersections_enabled = track_intersections;
    portEXIT_CRITICAL(&camera_mux);

    if (pending.default_pending) (void)Camera_setDefaultTurn(pending.default_angle);
    if (pending.turn_pending) {
        portENTER_CRITICAL(&camera_mux);
        const bool send_turn = commands.turn_id == pending.turn_id &&
            commands.turn_result == ESP_ERR_NOT_FINISHED;
        portEXIT_CRITICAL(&camera_mux);
        const esp_err_t result = send_turn ? Camera_setNextTurn(pending.turn_angle)
                                          : ESP_ERR_INVALID_STATE;
        portENTER_CRITICAL(&camera_mux);
        if (commands.turn_id == pending.turn_id &&
            commands.turn_result == ESP_ERR_NOT_FINISHED) {
            commands.turn_result = result;
        }
        portEXIT_CRITICAL(&camera_mux);
    }
    if (pending.lamp_pending) (void)Camera_SetLamp(pending.lamp_on);

    // One frame-consuming request at a time. Normal line following only needs
    // main features; use ALL on a later frame when the vector flags a junction
    // whose coordinates were not included in the one-shot MAIN event.
    const bool read_all = intersections_enabled && read_intersections_next;
    CamFeature_t features = {0};
    const esp_err_t result = read_all ? Camera_ReadIntersections(&features)
                                    : Camera_ReadMainFeatures(&features);
    const int64_t now_us = esp_timer_get_time();
    const int8_t lamp_state = Camera_GetLampState();
    portENTER_CRITICAL(&camera_mux);
    snapshot.lamp_state = lamp_state;
    if (read_all) snapshot.intersection_status = result;
    else snapshot.frame_status = result;
    if (result == ESP_OK) {
        if (read_all) {
            snapshot.intersection_features = features;
            snapshot.intersection_time_us = now_us;
            snapshot.intersection_sequence++;
        } else {
            snapshot.main_features = features;
            snapshot.frame_time_us = now_us;
            snapshot.frame_sequence++;
            const bool clear = features.numVectors > 0 &&
                !(features.vectors[0].m_flags & CAMERA_VECTOR_FLAG_INTERSECTION_PRESENT);
            if (features.numIntersections > 0 || clear) {
                snapshot.intersection_features = features;
                snapshot.intersection_time_us = now_us;
                snapshot.intersection_sequence++;
            }
        }
    }
    portEXIT_CRITICAL(&camera_mux);

    if (result == ESP_OK) {
        read_intersections_next = !read_all && intersections_enabled &&
            features.numVectors > 0 && features.numIntersections == 0 &&
            (features.vectors[0].m_flags & CAMERA_VECTOR_FLAG_INTERSECTION_PRESENT);
    } else if (result != ESP_ERR_NOT_FINISHED) {
        // An ALL failure must never starve the primary vector stream.
        read_intersections_next = false;
    }
}

static void CameraService_Task(void *parameters)
{
    (void)parameters;
    while (1) {
        CameraService_Process();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

esp_err_t CameraService_Start(void)
{
    if (camera_task != NULL) return ESP_ERR_INVALID_STATE;
    return xTaskCreate(CameraService_Task, "camera_task", 4096, NULL, 8,
                       &camera_task) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
