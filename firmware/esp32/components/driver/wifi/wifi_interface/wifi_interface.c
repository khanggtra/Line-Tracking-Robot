
#include "wifi_interface.h"

#include "wifi_core.h"
#include "wifi_tcp.h"
#include "wifi_ota.h"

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
        return err;
    }

    /* Start TCP server */
    err = WIFI_TCP_Start();

    if (err != ESP_OK)
    {
        return err;
    }

    err = WIFI_OTA_Init();

    if (err != ESP_OK)
    {
        return err;
    }

    wifi_initialized = true;

    return ESP_OK;
}

esp_err_t WIFI_UpdateTelemetry(const WIFI_Telemetry_t *data)
{
    return WIFI_TCP_UpdateTelemetry(data);
}

bool WIFI_TakeStartRequest(void)
{
    return WIFI_TCP_TakeStartRequest();
}

bool WIFI_TakeResetRequest(void)
{
    return WIFI_TCP_TakeResetRequest();
}

bool WIFI_GetManualCommand(WIFI_ManualCommand_t *command)
{
    return WIFI_TCP_GetManualCommand(command);
}

bool WIFI_IsClientConnected(void)
{
    return WIFI_TCP_IsClientConnected();
}

bool WIFI_TakeLampCommand(bool *on)
{
    return WIFI_TCP_TakeLampCommand(on);
}

bool WIFI_TakeControllerGains(float *k2, float *k3)
{
    return WIFI_TCP_TakeControllerGains(k2, k3);
}

bool WIFI_IsOtaInProgress(void)
{
    return WIFI_OTA_IsInProgress();
}
