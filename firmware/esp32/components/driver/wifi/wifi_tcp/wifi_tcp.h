#ifndef WIFI_TCP_H
#define WIFI_TCP_H

#include "esp_err.h"
#include "wifi_interface.h"

/* Start TCP server task */
esp_err_t WIFI_TCP_Start(void);

/* Update telemetry data */
esp_err_t WIFI_TCP_UpdateTelemetry(const WIFI_Telemetry_t *data);

/* Start command event */
bool WIFI_TCP_IsStartRequested(void);
void WIFI_TCP_ClearStartRequest(void);

/* Reset command event */
bool WIFI_TCP_IsResetRequested(void);
void WIFI_TCP_ClearResetRequest(void);

/* Manual control command interface */
bool WIFI_TCP_GetManualCommand(WIFI_ManualCommand_t *command);

/* Connection status */
bool WIFI_TCP_IsClientConnected(void);

#endif /* WIFI_TCP_H */