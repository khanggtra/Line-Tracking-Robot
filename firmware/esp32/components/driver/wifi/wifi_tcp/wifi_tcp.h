#ifndef WIFI_TCP_H
#define WIFI_TCP_H

#include "esp_err.h"
#include "wifi_interface.h"

/* Start TCP server task */
esp_err_t WIFI_TCP_Start(void);

/* Update telemetry data */
esp_err_t WIFI_TCP_UpdateTelemetry(const WIFI_Telemetry_t *data);

/* Read and clear each pending command event atomically. */
bool WIFI_TCP_TakeStartRequest(void);
bool WIFI_TCP_TakeResetRequest(void);

/* Manual control command interface */
bool WIFI_TCP_GetManualCommand(WIFI_ManualCommand_t *command);
bool WIFI_TCP_TakeLampCommand(bool *on);
bool WIFI_TCP_TakeControllerGains(float *k2, float *k3);

/* Connection status */
bool WIFI_TCP_IsClientConnected(void);

#endif /* WIFI_TCP_H */
