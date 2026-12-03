#include "operate.h"
#include "output.h"
#include "line_tracking.h"
#include "slaveunit_interface.h"
#include "sampling_manager.h"
#include "controller.h"
#include "wifi_interface.h"
#include "freertos/FreeRTOS.h"

#include <math.h>

static portMUX_TYPE robotStateMux = portMUX_INITIALIZER_UNLOCKED;
static RobotState_t robotState = ROBOT_IDLE;
static WIFI_ManualCommand_t manualCommand = {0};

void Operate_Init(void)
{
    Operate_SetState(ROBOT_IDLE);
    manualCommand = (WIFI_ManualCommand_t){0};
    Controller_Init();
}

RobotState_t Operate_GetState(void)
{
    taskENTER_CRITICAL(&robotStateMux);
    RobotState_t state = robotState;
    taskEXIT_CRITICAL(&robotStateMux);

    return state;
}

void Operate_SetState(RobotState_t newState)
{
    taskENTER_CRITICAL(&robotStateMux);
    robotState = newState;
    taskEXIT_CRITICAL(&robotStateMux);
}

static void Idle(void);

void Operate_Run(void)
{
    Output_setStateUpdated(0U);
    if (WIFI_IsResetRequested())
    {
        WIFI_ClearResetRequest();
        WIFI_ClearStartRequest();
        WIFI_ManualCommand_t discardedCommand;
        WIFI_GetManualCommand(&discardedCommand);
        manualCommand.velocity_mps = 0.0f;
        manualCommand.angle_ddegrees = 0;
        Line_Reset();
        Controller_Init();
        Output_stopOutput();
        Operate_SetState(ROBOT_IDLE);
        return;
    }
    else
    {
        if (WIFI_IsStartRequested())
        {
            WIFI_ClearStartRequest();
            Operate_SetState(ROBOT_RUNNING);
        }

        if (WIFI_GetManualCommand(&manualCommand))
        {
            Operate_SetState(ROBOT_MANUAL);
        }
    }

    switch (Operate_GetState())
    {
        case ROBOT_RUNNING: {
            if (Line_isEndLine())
            {
                Operate_SetState(ROBOT_DONE);
                Output_stopOutput();
                break;
            }
            if (!Line_isLineDetected())
            {
                Operate_SetState(ROBOT_ERROR);
                Output_stopOutput();
                break;
            }

            Control_t control = Controller_update();
            Output_setSpeed(control.v_c_rpm);
            Output_setAngle(control.angle_c_ddegrees);
            break;
        }
        case ROBOT_MANUAL: {
            if (!WIFI_IsClientConnected())
            {
                manualCommand.velocity_mps = 0.0f;
                manualCommand.angle_ddegrees = 0;
                Operate_SetState(ROBOT_IDLE);
                Output_stopOutput();
                break;
            }

            const float wheel_circumference_m =
                M_PI * (WHEEL_DIAMETER / 1000.0f);
            uint16_t speed_rpm = (uint16_t)(
                manualCommand.velocity_mps * 60.0f * RATIO /
                wheel_circumference_m + 0.5f);

            Output_setSpeed(speed_rpm);
            Output_setAngle(manualCommand.angle_ddegrees);
            break;
        }
        case ROBOT_IDLE:
            Idle();
            break;
        case ROBOT_MEASURING:
        case ROBOT_DONE:
            Output_stopOutput();
            break;
        case ROBOT_PAUSED:
            Output_stopOutput();
            break;
        case ROBOT_ERROR:
            Output_stopOutput();
            break;
        default:
            Output_stopOutput();
            break;
    }
}

static void Idle(void){
    Output_stopOutput();
    static FeedbackData_t feedbackData;
    Slave_getFeedback(&feedbackData); // Get feedback data from the slave unit

    if (feedbackData.Fb_button_pressed){
        Operate_SetState(ROBOT_RUNNING);
        Output_setStateUpdated(1U);
    }
}
