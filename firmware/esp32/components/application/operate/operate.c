#include "operate.h"
#include "output.h"
#include "line_tracking.h"
#include "slaveunit_interface.h"
#include "wsensor.h"
#include "sampling_manager.h"
#include "controller.h"
#include "wifi_interface.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <math.h>

#define LOAD_PRESENT_ADC_THRESHOLD 800U
#define LOAD_2KG_ADC_THRESHOLD     1050U
#define LOAD_CONFIRM_TIME_US      2000000LL

static const char *TAG = "OPERATE";
static portMUX_TYPE robotStateMux = portMUX_INITIALIZER_UNLOCKED;
static RobotState_t robotState = ROBOT_IDLE;
static WIFI_ManualCommand_t manualCommand = {0};
static bool buttonFeedbackSeen;
static int64_t measurementStartUs = -1;
static float payloadMassKg;

static void SetPayloadMassKg(float mass_kg);
static void ProcessMeasurement(void);

void Operate_Init(void)
{
    Operate_SetState(ROBOT_IDLE);
    measurementStartUs = -1;
    SetPayloadMassKg(0.0f);
    manualCommand = (WIFI_ManualCommand_t){0};
    buttonFeedbackSeen = false;
    Controller_Init();
    esp_err_t err = WS_Init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Weight sensor initialization failed: %s", esp_err_to_name(err));
    }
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
    if (robotState != newState) {
        measurementStartUs = -1;
    }
    robotState = newState;
    taskEXIT_CRITICAL(&robotStateMux);
}

float Operate_GetPayloadMassKg(void)
{
    taskENTER_CRITICAL(&robotStateMux);
    const float mass_kg = payloadMassKg;
    taskEXIT_CRITICAL(&robotStateMux);

    return mass_kg;
}

static void SetPayloadMassKg(float mass_kg)
{
    taskENTER_CRITICAL(&robotStateMux);
    payloadMassKg = mass_kg;
    taskEXIT_CRITICAL(&robotStateMux);
}

static void StartRunning(void)
{
    const RobotState_t state = Operate_GetState();
    if (state == ROBOT_MEASURING) {
        return;
    }
    if (state == ROBOT_DONE) {
        Line_SetRoute(MOVING_TO_LOAD);
        SetPayloadMassKg(0.0f);
    }

    Controller_Reset();
    Controller_SetDVelocity(VELOCITY_DEFAULT);
    Operate_SetState(ROBOT_RUNNING);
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
        ESP_LOGI(TAG, "STM32 button received: state=%d line=%d route=%d",
                 (int)Operate_GetState(), (int)Line_isLineDetected(),
                 (int)Line_GetRoute());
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
        SetPayloadMassKg(0.0f);
        Output_stopOutput();
        Operate_SetState(ROBOT_IDLE);
        return;
    }
    else
    {
        if (WIFI_IsStartRequested())
        {
            WIFI_ClearStartRequest();
            StartRunning();
        }

        if (WIFI_GetManualCommand(&manualCommand))
        {
            Operate_SetState(ROBOT_MANUAL);
        }
    }

    switch (Operate_GetState())
    {
        case ROBOT_RUNNING: {
            switch (Line_GetRoute()) {
                case ARRIVED_AT_LOAD:
                case LOADING:
                    ESP_LOGI(TAG, "Arrived at loading point; stopping for measurement");
                    Controller_Reset();
                    Output_stopOutput();
                    Line_SetRoute(LOADING);
                    SetPayloadMassKg(0.0f);
                    Operate_SetState(ROBOT_MEASURING);
                    return;
                case ARRIVED_AT_DEST:
                    ESP_LOGI(TAG, "Arrived at destination; stopping in DONE");
                    Controller_Reset();
                    Output_stopOutput();
                    Operate_SetState(ROBOT_DONE);
                    return;
                case MOVING_TO_LOAD:
                case MOVING_TO_DEST:
                    Controller_SetDVelocity(VELOCITY_DEFAULT);
                    break;
                case APPROACHING_LOAD:
                case APPROACHING_DEST:
                    Controller_SetDVelocity(VELOCITY_LOW);
                    break;
                default:
                    Output_stopOutput();
                    Operate_SetState(ROBOT_ERROR);
                    return;
            }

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
            Output_stopOutput();
            ProcessMeasurement();
            break;
        case ROBOT_PAUSED:
            Output_stopOutput();
            break;
        default:
            Output_stopOutput();
            break;
    }
}

static void ProcessMeasurement(void)
{
    uint16_t adc_raw;
    if (WS_GetADC(&adc_raw) != ESP_OK || adc_raw <= LOAD_PRESENT_ADC_THRESHOLD) {
        measurementStartUs = -1;
        return;
    }

    const int64_t now_us = esp_timer_get_time();
    if (measurementStartUs < 0) {
        measurementStartUs = now_us;
        return;
    }
    if (now_us - measurementStartUs < LOAD_CONFIRM_TIME_US) {
        return;
    }

    // Exactly 3000 belongs to the 1 kg range; only values above it mean 2 kg.
    const float mass_kg = adc_raw > LOAD_2KG_ADC_THRESHOLD ? 2.0f : 1.0f;
    const int16_t turn_deg = mass_kg == 1.0f ? 90 : -90;
    const esp_err_t err = Line_setNextTurn(turn_deg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Cannot set loading turn; staying stopped: %s", esp_err_to_name(err));
        return;
    }

    SetPayloadMassKg(mass_kg);
    Controller_Reset();
    Line_SetRoute(MOVING_TO_DEST);
    Controller_SetDVelocity(VELOCITY_DEFAULT);
    Operate_SetState(ROBOT_RUNNING);
    ESP_LOGI(TAG, "Load confirmed: ADC=%u mass=%.0f kg next_turn=%d deg",
             (unsigned int)adc_raw, (double)mass_kg, (int)turn_deg);
}

static void WaitForStart(bool button_start_requested){
    Output_stopOutput();

    if (button_start_requested){
        StartRunning();
        ESP_LOGI(TAG, "Physical button starts a new RUNNING cycle");
    }
}
