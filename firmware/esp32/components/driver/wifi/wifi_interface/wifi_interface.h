
#ifndef WIFI_INTERFACE_H
#define WIFI_INTERFACE_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum
{
    WIFI_ROBOT_STATE_IDLE = 0,
    WIFI_ROBOT_STATE_RUNNING,
    WIFI_ROBOT_STATE_MANUAL,
    WIFI_ROBOT_STATE_MEASURING,
    WIFI_ROBOT_STATE_DONE,
    WIFI_ROBOT_STATE_PAUSED,
    WIFI_ROBOT_STATE_ERROR
} WIFI_RobotState_t;

/* Main line vector in Pixy2 image coordinates (pixels). */
typedef struct
{
    bool valid;
    uint8_t x0;
    uint8_t y0;
    uint8_t x1;
    uint8_t y1;
    uint8_t index;
} WIFI_LineVector_t;

/* Robot telemetry data */
typedef struct
{
    float velocity_mps;
    float payload_mass_kg;
    float line_error_mm;

    bool line_detected;

    WIFI_RobotState_t state;

    WIFI_LineVector_t line_vector;

} WIFI_Telemetry_t;

typedef struct
{
    float velocity_mps;
    int16_t angle_ddegrees;
} WIFI_ManualCommand_t;

/* Initialization */
esp_err_t WIFI_Init(void);

/* Telemetry interface */
esp_err_t WIFI_UpdateTelemetry(const WIFI_Telemetry_t *data);

/* Command event interface */
bool WIFI_IsStartRequested(void);

void WIFI_ClearStartRequest(void);

/* Reset command event interface */
bool WIFI_IsResetRequested(void);
void WIFI_ClearResetRequest(void);

/* Manual control command interface */
bool WIFI_GetManualCommand(WIFI_ManualCommand_t *command);

/* Connection status */
bool WIFI_IsClientConnected(void);

/* OTA status */
bool WIFI_IsOtaInProgress(void);

#endif /* WIFI_INTERFACE_H */
