#include "operate.h"
#include "output.h"
#include "line_tracking.h"
#include "slaveunit_interface.h"
#include "sampling_manager.h"
#include "controller.h"
#include "wifi_interface.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"

#include <math.h>

static const char *TAG = "OPERATE";
static portMUX_TYPE robotStateMux = portMUX_INITIALIZER_UNLOCKED;
static RobotState_t robotState = ROBOT_IDLE;
static WIFI_ManualCommand_t manualCommand = {0};
static bool buttonFeedbackSeen;

void Operate_Init(void)
{
    Operate_SetState(ROBOT_IDLE);
    manualCommand = (WIFI_ManualCommand_t){0};
    buttonFeedbackSeen = false;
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

static void WaitForStart(bool button_start_requested);

void Operate_Run(void)
{
    FeedbackData_t feedback;
    Slave_getFeedback(&feedback);
    const bool button_pressed = feedback.Fb_button_pressed != 0U;
    const bool button_start_requested = button_pressed && !buttonFeedbackSeen;
    buttonFeedbackSeen = button_pressed;
    if (button_start_requested) {
        ESP_LOGI(TAG, "STM32 button received: state=%d line=%d end=%d",
                 (int)Operate_GetState(), (int)Line_isLineDetected(),
                 (int)Line_isEndLine());
    }
    // Keep acknowledging until STM32 reports that the button event is cleared.
    Output_setStateUpdated(button_pressed ? 1U : 0U);
    if (WIFI_IsResetRequested())
    {
        WIFI_ClearResetRequest();
        WIFI_ClearStartRequest();
        WIFI_ManualCommand_t discardedCommand;
        WIFI_GetManualCommand(&discardedCommand);
        Controller_Reset();
        Line_Reset();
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
            // if (Line_isEndLine())
            // {
            //     ESP_LOGI(TAG, "End of line detected; stopping in DONE");
            //     Operate_SetState(ROBOT_DONE);
            //     Output_stopOutput();
            //     break;
            // }
            if (!Line_isLineDetected())
            {
                ESP_LOGW(TAG, "Line unavailable; stopping in ERROR");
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
                Controller_Reset();
                Operate_SetState(ROBOT_IDLE);
                Output_stopOutput();
                break;
            }

            const float wheel_circumference_m =
                M_PI * (WHEEL_DIAMETER / 1000.0f);
            uint16_t speed_rpm = (uint16_t)(
                manualCommand.velocity_mps * 60.0f * MOTOR2WHEEL_RATIO /
                wheel_circumference_m + 0.5f);

            Output_setSpeed(speed_rpm);
            Output_setAngle(manualCommand.angle_ddegrees);
            break;
        }
        case ROBOT_IDLE:
        case ROBOT_DONE:
        case ROBOT_ERROR:
            WaitForStart(button_start_requested);
            break;
        case ROBOT_MEASURING:
        case ROBOT_PAUSED:
            Output_stopOutput();
            break;
        default:
            Output_stopOutput();
            break;
    }
}

static void WaitForStart(bool button_start_requested){
    Output_stopOutput();

    if (button_start_requested){
        Controller_Reset();
        Operate_SetState(ROBOT_RUNNING);
        ESP_LOGI(TAG, "Physical button starts a new RUNNING cycle");
    }
}
