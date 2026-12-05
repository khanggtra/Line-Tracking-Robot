#include "app_task.h"
#include "board.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "scheduler.h"
#include "sampling_manager.h"

static const char *TAG = "APP_TASK";

#if APP_WIFI_ENABLED
#define APP_TELEMETRY_TASK_STACK_SIZE 3072
#define APP_TELEMETRY_TASK_PRIORITY   4
#define APP_TELEMETRY_PERIOD_MS       100

static void telemetry_task(void *pvParameters)
{
    (void)pvParameters;

    TickType_t last_wake_time = xTaskGetTickCount();
    while (1)
    {
        esp_err_t err = Sampling_sendStatus();
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "Telemetry update failed: %s", esp_err_to_name(err));
        }

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(APP_TELEMETRY_PERIOD_MS)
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
        ESP_LOGE(TAG, "Wi-Fi initialization failed: %s", esp_err_to_name(err));
        return err;
    }
#else
    ESP_LOGI(TAG, "Wi-Fi disabled; use the physical button to start the robot");
#endif
    Scheduler_Init();

    err = Scheduler_Start();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Scheduler task creation failed: %s", esp_err_to_name(err));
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
        ESP_LOGE(TAG, "Telemetry task creation failed");
        return ESP_ERR_NO_MEM;
    }
#endif

    return ESP_OK;
}
