#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Robot operating states */
typedef enum
{
    ROBOT_IDLE = 0,
    ROBOT_RUNNING,
    ROBOT_MANUAL,
    ROBOT_MEASURING,
    ROBOT_DONE,
    ROBOT_PAUSED,
    ROBOT_ERROR
} RobotState_t;

/* Robot telemetry data */
typedef struct
{
    float velocity_mps;
    float payload_mass_kg;
    float line_error_mm;

    bool line_detected;

    RobotState_t state;

} Telemetry_t;

void Robot_Init(void);
esp_err_t Robot_Start(void);
void Robot_SetState(RobotState_t newState);
RobotState_t Robot_GetState(void);

void Robot_Task(void *pvParameters);
void Robot_Operate(void);

#endif /*ROBOT_H*/