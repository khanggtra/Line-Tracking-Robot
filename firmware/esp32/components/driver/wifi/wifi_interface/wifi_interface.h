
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

/* Main line vector after the firmware's pixel2mm conversion. */
typedef struct
{
    bool valid;
    float x0;
    float y0;
    float x1;
    float y1;
    uint8_t index;
} WIFI_LineVector_t;

/* Robot telemetry data */
typedef struct
{
    float velocity_mps;
    int16_t motor_speed_rpm; // Raw measured RPM returned by STM32 over SPI.
    uint16_t displacement_mm; // Raw measured displacement returned by STM32.
    float payload_mass_kg;
    int32_t wsensor_adc; // Raw ADC (0..4095); -1 if unavailable.
    int8_t camera_lamp_on; // -1 unknown, 0 off, 1 on; acknowledged by Pixy2.
    float line_error_mm;
    float controller_k2;
    float controller_k3;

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

/* Read and clear each pending command event atomically. */
bool WIFI_TakeStartRequest(void);
bool WIFI_TakeResetRequest(void);

/* Manual control command interface */
bool WIFI_GetManualCommand(WIFI_ManualCommand_t *command);
// Take the latest lamp request without changing the robot operating state.
bool WIFI_TakeLampCommand(bool *on);
// Take the latest complete gain pair; applied by the control task.
bool WIFI_TakeControllerGains(float *k2, float *k3);

/* Connection status */
bool WIFI_IsClientConnected(void);

/* OTA status */
bool WIFI_IsOtaInProgress(void);

#endif /* WIFI_INTERFACE_H */
