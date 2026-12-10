#include "app_task.h"
#include "board.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "scheduler.h"
#include "camera_service.h"
#include "telemetry.h"
#include "wifi_interface.h"

#if APP_WIFI_ENABLED
#define APP_TELEMETRY_TASK_STACK_SIZE 3072
#define APP_TELEMETRY_TASK_PRIORITY   4

static void telemetry_task(void *pvParameters)
{
    (void)pvParameters;

    TickType_t last_wake_time = xTaskGetTickCount();
    while (1)
    {
        (void)Telemetry_Update();

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(WIFI_TELEMETRY_PERIOD_MS)
        );
    }
}
#endif

esp_err_t app_task_init(void)
{
    esp_err_t err;

#if APP_WIFI_ENABLED
    err = WIFI_Init();
    if (err != ESP_OK)
    {
        return err;
    }
#endif
    CameraService_Init();
    Scheduler_Init();

    err = CameraService_Start();
    if (err != ESP_OK) {
        return err;
    }

    err = Scheduler_Start();
    if (err != ESP_OK)
    {
        return err;
    }

#if APP_WIFI_ENABLED
    BaseType_t result = xTaskCreate(
        telemetry_task,
        "telemetry_task",
        APP_TELEMETRY_TASK_STACK_SIZE,
        NULL,
        APP_TELEMETRY_TASK_PRIORITY,
        NULL
    );
    if (result != pdPASS)
    {
        return ESP_ERR_NO_MEM;
    }
#endif

    return ESP_OK;
}
