
#include "wifi_interface.h"

#include "wifi_core.h"
#include "wifi_tcp.h"
#include "wifi_ota.h"

#include "esp_log.h"

static const char *TAG = "WIFI_INTERFACE";

static bool wifi_initialized = false;

esp_err_t WIFI_Init(void)
{
    if (wifi_initialized)
    {
        return ESP_OK;
    }

    /* Initialize Wi-Fi Access Point */
    esp_err_t err = WIFI_CoreInit();

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Wi-Fi core initialization failed");
        return err;
    }

    /* Start TCP server */
    err = WIFI_TCP_Start();

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "TCP server initialization failed");
        return err;
    }

    err = WIFI_OTA_Init();

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "OTA initialization failed");
        return err;
    }


    wifi_initialized = true;

    ESP_LOGI(TAG, "Wi-Fi interface initialized successfully");

    return ESP_OK;
}

esp_err_t WIFI_UpdateTelemetry(const WIFI_Telemetry_t *data)
{

    return WIFI_TCP_UpdateTelemetry(data);
}

bool WIFI_IsStartRequested(void)
{
    return WIFI_TCP_IsStartRequested();
}

void WIFI_ClearStartRequest(void)
{
    WIFI_TCP_ClearStartRequest();
}

bool WIFI_IsResetRequested(void)
{
    return WIFI_TCP_IsResetRequested();
}

void WIFI_ClearResetRequest(void)
{
    WIFI_TCP_ClearResetRequest();
}

bool WIFI_GetManualCommand(WIFI_ManualCommand_t *command)
{
    return WIFI_TCP_GetManualCommand(command);
}

bool WIFI_IsClientConnected(void)
{
    return WIFI_TCP_IsClientConnected();
}


bool WIFI_IsOtaInProgress(void)
{
    return WIFI_OTA_IsInProgress();
}
