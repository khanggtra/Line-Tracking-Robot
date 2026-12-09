#ifndef OPERATE_H
#define OPERATE_H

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

// Automatic mission phases; stopped modes retain the last active phase.
typedef enum {
    ROUTE_TO_LOAD = 0,
    ROUTE_LEAVING_LOAD,
    ROUTE_TO_TURN,
    ROUTE_TURNING,
    ROUTE_TO_DEST
} RoutePhase_t;

void Operate_Init(void);
void Operate_SetState(RobotState_t newState);
RobotState_t Operate_GetState(void);
RoutePhase_t Operate_GetRoutePhase(void);

// Confirmed load from the ADC measurement, in kilograms (0 until confirmed).
float Operate_GetPayloadMassKg(void);

// Select output references after the scheduler samples the robot.
void Operate_Run(void);

#endif /*OPERATE_H*/
