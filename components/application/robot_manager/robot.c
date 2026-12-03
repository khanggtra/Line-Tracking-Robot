#include "robot.h"
#include "scheduler.h"
#include "output.h"
#include "line_tracking.h"
#include "slaveunit_interface.h"
#include "sampling_manager.h"
#include "wifi_interface.h"

static portMUX_TYPE robotStateMux = portMUX_INITIALIZER_UNLOCKED;
static RobotState_t robotState = ROBOT_IDLE;
static TaskHandle_t robotTaskHandle = NULL;
static WIFI_ManualCommand_t manualCommand = {0};

void Robot_Init(void)
{
    Scheduler_Init();
}

RobotState_t Robot_GetState(void)
{
    taskENTER_CRITICAL(&robotStateMux);
    RobotState_t state = robotState;
    taskEXIT_CRITICAL(&robotStateMux);

    return state;
}

void Robot_SetState(RobotState_t newState)
{
    taskENTER_CRITICAL(&robotStateMux);
    robotState = newState;
    taskEXIT_CRITICAL(&robotStateMux);

    if (robotTaskHandle != NULL)
    {
        xTaskNotifyGive(robotTaskHandle);
    }
}

static void Idle(void);

void Robot_Operate(void)
{
    if (WIFI_IsResetRequested())
    {
        WIFI_ClearResetRequest();
        WIFI_ClearStartRequest();
        WIFI_ManualCommand_t discardedCommand;
        WIFI_GetManualCommand(&discardedCommand);
        manualCommand.velocity_mps = 0.0f;
        manualCommand.angle_ddegrees = 0;
        Line_Reset();
        Output_stopOutput();
        Robot_SetState(ROBOT_IDLE);
    }
    else
    {
        if (WIFI_IsStartRequested())
        {
            WIFI_ClearStartRequest();
            Robot_SetState(ROBOT_RUNNING);
        }

        if (WIFI_GetManualCommand(&manualCommand))
        {
            Robot_SetState(ROBOT_MANUAL);
        }
    }

    switch (Robot_GetState())
    {
        case ROBOT_RUNNING:
            Scheduler_runCycle();
            if(!Line_isLineDetected()){
                Robot_SetState(ROBOT_ERROR);
            }
            break;
        case ROBOT_MANUAL:
            if (!WIFI_IsClientConnected())
            {
                manualCommand.velocity_mps = 0.0f;
                manualCommand.angle_ddegrees = 0;
                Robot_SetState(ROBOT_IDLE);
                Output_stopOutput();
                break;
            }

            const float wheel_circumference_m =
                3.14159265358979323846f * (WHEEL_DIAMETER / 1000.0f);
            uint16_t speed_rpm = (uint16_t)(
                manualCommand.velocity_mps * 60.0f * RATIO /
                wheel_circumference_m + 0.5f);

            Output_setSpeed(speed_rpm);
            Output_setAngle(manualCommand.angle_ddegrees);
            Output_runOutput();
            vTaskDelay(pdMS_TO_TICKS(50));
            break;
        case ROBOT_IDLE:
            Idle();
            break;
        case ROBOT_MEASURING:
        case ROBOT_DONE:
            Output_stopOutput();
            if(WIFI_IsResetRequested()){
                Robot_SetState(ROBOT_IDLE);
                WIFI_ClearResetRequest();
            }
            break;
        case ROBOT_PAUSED:
            Output_stopOutput();
            break;
        case ROBOT_ERROR:
            Output_stopOutput();
            if(WIFI_IsResetRequested()){
                Robot_SetState(ROBOT_IDLE);
                WIFI_ClearResetRequest();
            }
            break;
        default:
            Output_stopOutput();
            break;
    }
}

void Robot_Task(void *pvParameters)
{
    (void)pvParameters;

    robotTaskHandle = xTaskGetCurrentTaskHandle();

    while (1)
    {
        Robot_Operate();
    }
}

esp_err_t Robot_Start(void)
{
    BaseType_t result = xTaskCreate(
        Robot_Task,
        "Robot_Task",
        4096,
        NULL,
        10,
        &robotTaskHandle
    );

    return result == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

static void Idle(void){
    Output_stopOutput();
    Slave_ready2Com();
    static FeedbackData_t feedbackData;
    static CommandData_t commandData;
    Slave_getFeedback(&feedbackData); // Get feedback data from the slave unit

    if (feedbackData.Fb_button_pressed){
        Robot_SetState(ROBOT_RUNNING);
        commandData.Cmd_state_updated = 1; // Indicate that the command state has been updated
        Slave_setCommand(commandData); // Send command data to the slave unit
        Slave_ready2Com(); // Ready to communicate with the slave unit
        commandData.Cmd_state_updated = 0; // Reset the command state updated flag
        Slave_setCommand(commandData); // Send command data to the slave unit
    }

    Sampling_updateSample(); // Update the sampling manager to handle any necessary sampling tasks
    Sampling_sendStatus(); // Send the status of the robot via Wi-Fi
    vTaskDelay(pdMS_TO_TICKS(100));
}