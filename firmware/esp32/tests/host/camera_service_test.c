#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "camera_service.h"
#include "line_tracking_config.h"
#include "sampling_manager.h"
#include "telemetry.h"
#include "wifi_interface.h"
#include "operate.h"
#include "wsensor.h"
#include "freertos/task.h"

static int64_t now_us;
static int64_t io_delay_us;
static bool worker;
static unsigned int uart_calls, main_calls, all_calls, lamp_calls;
static CamFeature_t main_frame, all_frame;
static esp_err_t main_result, all_result, turn_result, init_result;
static int8_t lamp_state;
static int16_t turn_angle;
static uint32_t superseding_turn;
static bool supersede_during_ack;
static uint32_t cancel_during_default;
static WIFI_Telemetry_t telemetry;

int64_t esp_timer_get_time(void) { return now_us; }
void vTaskDelay(TickType_t ticks) { now_us += ticks * 1000LL; }
BaseType_t xTaskCreate(TaskFunction_t task, const char *name, uint32_t stack,
                      void *parameters, UBaseType_t priority, TaskHandle_t *handle)
{
    (void)task; (void)parameters;
    assert(strcmp(name, "camera_task") == 0 && stack >= 4096 && priority < 10);
    *handle = (TaskHandle_t)&now_us;
    return pdPASS;
}

static void UartOperation(void)
{
    assert(worker); // No initialization, polling, lamp or turn I/O on control task.
    uart_calls++;
    now_us += io_delay_us;
}

esp_err_t Camera_Init(void) { UartOperation(); lamp_state = 0; return init_result; }
int8_t Camera_GetLampState(void) { assert(worker); return lamp_state; }
esp_err_t Camera_SetLamp(bool on) { UartOperation(); lamp_calls++; lamp_state = on; return ESP_OK; }
esp_err_t Camera_setDefaultTurn(int16_t angle)
{
    UartOperation(); (void)angle;
    if (cancel_during_default != 0) CameraService_CancelNextTurn(cancel_during_default);
    return ESP_OK;
}
esp_err_t Camera_setNextTurn(int16_t angle)
{
    UartOperation();
    turn_angle = angle;
    if (supersede_during_ack) {
        supersede_during_ack = false;
        assert(CameraService_RequestNextTurn(-60, &superseding_turn) == ESP_OK);
    }
    return turn_result;
}
esp_err_t Camera_ReadMainFeatures(CamFeature_t *out)
{
    UartOperation(); main_calls++;
    if (main_result == ESP_OK) *out = main_frame;
    return main_result;
}
esp_err_t Camera_ReadIntersections(CamFeature_t *out)
{
    UartOperation(); all_calls++;
    if (all_result == ESP_OK) *out = all_frame;
    return all_result;
}
esp_err_t WS_Init(void) { return ESP_OK; }
esp_err_t WS_GetADC(uint16_t *value) { *value = 1234; return ESP_OK; }
void Slave_getFeedback(FeedbackData_t *out) { *out = (FeedbackData_t){0}; }
float Operate_GetPayloadMassKg(void) { return 0; }
RobotState_t Operate_GetState(void) { return ROBOT_RUNNING; }
esp_err_t WIFI_UpdateTelemetry(const WIFI_Telemetry_t *value) { telemetry = *value; return ESP_OK; }

static void Process(void)
{
    worker = true;
    CameraService_Process();
    worker = false;
}

static SamplingManager_t Sample(void)
{
    const int64_t before = now_us;
    const unsigned int calls_before = uart_calls;
    Sampling_updateSample(true);
    SamplingManager_t sample;
    Sampling_getSample(&sample);
    assert(now_us == before && uart_calls == calls_before);
    return sample;
}

static void Initialize(void)
{
    now_us = 1000000;
    io_delay_us = 0;
    uart_calls = main_calls = all_calls = lamp_calls = 0;
    worker = supersede_during_ack = false;
    cancel_during_default = 0;
    main_result = all_result = turn_result = init_result = ESP_OK;
    main_frame = (CamFeature_t){.numVectors = 1};
    main_frame.vectors[0] = (Vector_t){
        .m_x0 = 39, .m_y0 = 50, .m_x1 = 39, .m_y1 = 0, .m_index = 7
    };
    all_frame = (CamFeature_t){0};
    CameraService_Init();
    Sampling_Init();
}

static void TestNonblockingControlAndExpiry(void)
{
    Initialize();
    assert(CameraService_Start() == ESP_OK);
    assert(uart_calls == 0);
    io_delay_us = 60000; // Every UART call spans three control periods.
    Process();
    SamplingManager_t sample = Sample();
    assert(sample.line.line_detected && sample.line.frame_new);
    const int64_t captured_us = sample.camera_sample_time_us;
    assert(captured_us == now_us);
    assert(Sample().line.frame_new == false);
    main_result = ESP_ERR_NOT_FINISHED;
    Process();
    sample = Sample();
    assert(sample.line.line_detected && !sample.line.frame_new);
    assert(sample.camera_sample_time_us == captured_us);
    main_result = ESP_ERR_TIMEOUT;
    Process();
    sample = Sample();
    assert(sample.line.line_detected && sample.camera_sample_time_us == captured_us);
    now_us = captured_us + LINE_SAMPLE_MAX_AGE_US + 1;
    sample = Sample();
    assert(!sample.line.line_detected && !sample.line.vector_valid);
    assert(sample.camera_sample_time_us == captured_us);
    assert(Telemetry_Update() == ESP_OK && !telemetry.line_vector.valid);
    main_result = ESP_OK;
    io_delay_us = 0;
    Process();
    assert(Sample().line.line_detected);
    puts("PASS: 60 ms UART never blocks sampling; BUSY/timeouts preserve timestamps, expire and recover");
}

static void TestSeparateIntersections(void)
{
    Initialize();
    main_frame.vectors[0].m_flags = CAMERA_VECTOR_FLAG_INTERSECTION_PRESENT;
    Process();
    SamplingManager_t sample = Sample();
    assert(sample.line.vector_valid && sample.line.intersections_present);
    assert(sample.line.intersection_count == 0);
    const int64_t vector_us = sample.camera_sample_time_us;
    all_result = ESP_ERR_NOT_FINISHED;
    now_us += 1000;
    Process();
    sample = Sample();
    assert(sample.line.vector_valid && sample.line.intersections_present);
    assert(!sample.line.frame_new && !sample.line.intersections_new);
    assert(sample.camera_sample_time_us == vector_us && all_calls == 1);
    all_result = ESP_ERR_TIMEOUT;
    Process();
    assert(Sample().line.vector_valid);
    Process(); // Retry MAIN after the ALL error.
    assert(main_calls == 2);
    assert(Sample().line.frame_new);
    all_result = ESP_OK;
    all_frame.numIntersections = 1;
    all_frame.intersections[0] = (Intersection_t){.m_x = 39, .m_y = 32, .m_n = 3};
    now_us += 20000;
    Process();
    sample = Sample();
    assert(sample.line.vector_valid && !sample.line.frame_new);
    assert(sample.line.intersections_new && sample.line.intersection_count == 1);
    assert(sample.camera_sample_time_us == vector_us + 1000);
    assert(!Sample().line.intersections_new);
    // Explicit MAIN presence=clear retires the old coordinates immediately.
    main_frame.vectors[0].m_flags = 0;
    now_us += 20000;
    Process();
    sample = Sample();
    assert(sample.line.intersections_valid && sample.line.intersections_new);
    assert(!sample.line.intersections_present && sample.line.intersection_count == 0);
    const unsigned int all_before = all_calls;
    for (int i = 0; i < 5; i++) { now_us += 20000; Process(); }
    assert(all_calls == all_before);
    puts("PASS: optional ALL failure preserves MAIN; independent junction updates and no redundant ALL polling");
}

static void TestDistinctMissingFrames(void)
{
    Initialize();
    Process();
    assert(Sample().line.line_detected);
    main_frame.numVectors = 0;
    for (unsigned int frame = 1; frame <= LINE_LOST_FRAME_LIMIT; frame++) {
        now_us += 10000;
        Process();
        SamplingManager_t sample = Sample();
        assert(sample.line.line_detected == (frame < LINE_LOST_FRAME_LIMIT));
        for (int repeat = 0; repeat < 10; repeat++) {
            sample = Sample();
            assert(!sample.line.frame_new);
            assert(sample.line.line_detected == (frame < LINE_LOST_FRAME_LIMIT));
        }
    }
    puts("PASS: missing-line counter counts new camera frames, not repeated control reads");
}

static void TestCommandsAndAcknowledgments(void)
{
    Initialize();
    uint32_t id;
    assert(CameraService_RequestNextTurn(181, &id) == ESP_ERR_INVALID_ARG);
    assert(CameraService_RequestNextTurn(60, &id) == ESP_OK);
    assert(CameraService_RequestLamp(true) == ESP_OK);
    assert(CameraService_RequestLamp(false) == ESP_OK);
    assert(CameraService_RequestDefaultTurn(0) == ESP_OK);
    assert(uart_calls == 0);
    assert(CameraService_GetNextTurnResult(id) == ESP_ERR_NOT_FINISHED);
    Process();
    assert(turn_angle == 60 && lamp_calls == 1 && lamp_state == 0);
    assert(CameraService_GetNextTurnResult(id) == ESP_OK);
    assert(CameraService_RequestDefaultTurn(0) == ESP_OK);
    assert(CameraService_RequestNextTurn(20, &id) == ESP_OK);
    cancel_during_default = id;
    Process();
    assert(turn_angle == 60 && CameraService_GetNextTurnResult(id) == ESP_ERR_INVALID_STATE);
    cancel_during_default = 0;
    assert(CameraService_RequestNextTurn(30, &id) == ESP_OK);
    CameraService_CancelNextTurn(id);
    Process();
    assert(turn_angle == 60 && CameraService_GetNextTurnResult(id) == ESP_ERR_INVALID_STATE);
    assert(CameraService_RequestNextTurn(45, &id) == ESP_OK);
    supersede_during_ack = true;
    Process();
    assert(CameraService_GetNextTurnResult(id) == ESP_ERR_INVALID_STATE);
    assert(CameraService_GetNextTurnResult(superseding_turn) == ESP_ERR_NOT_FINISHED);
    turn_result = ESP_ERR_TIMEOUT;
    Process();
    assert(turn_angle == -60);
    assert(CameraService_GetNextTurnResult(superseding_turn) == ESP_ERR_TIMEOUT);
    puts("PASS: command mailboxes do no UART; only the matching ACK completes a turn");
}

static void TestResetKeepsRecentVectorAndInitRetry(void)
{
    Initialize();
    init_result = ESP_ERR_TIMEOUT;
    Process();
    assert(!Sample().line.line_detected);
    const unsigned int calls = uart_calls;
    now_us += 1000;
    Process();
    assert(uart_calls == calls);
    now_us += 500000;
    init_result = ESP_OK;
    main_frame.numIntersections = 1;
    main_frame.intersections[0] = (Intersection_t){.m_x = 39, .m_y = 10};
    Process();
    SamplingManager_t sample = Sample();
    assert(sample.line.line_detected && sample.line.intersections_new);
    const int64_t vector_us = sample.camera_sample_time_us;
    Line_Reset();
    sample = Sample();
    assert(sample.line.line_detected && !sample.line.frame_new);
    assert(!sample.line.intersections_new && sample.line.intersection_count == 0);
    assert(sample.camera_sample_time_us == vector_us);
    now_us += LINE_SAMPLE_MAX_AGE_US + 1;
    Line_Reset();
    assert(!Sample().line.line_detected);
    puts("PASS: initialization retries; mission reset keeps only recent steering and discards old junction events");
}

int main(void)
{
    TestNonblockingControlAndExpiry();
    TestSeparateIntersections();
    TestDistinctMissingFrames();
    TestCommandsAndAcknowledgments();
    TestResetKeepsRecentVectorAndInitRetry();
    puts("All camera service tests passed.");
    return 0;
}
