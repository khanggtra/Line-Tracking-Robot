#include "operate.h"
#include "operate_config.h"
#include "robot_model.h"
#include "output.h"
#include "line_tracking.h"
#include "sampling_manager.h"
#include "camera_service.h"
#include "controller.h"
#include "camera_interface.h"
#include "wifi_interface.h"
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"

static portMUX_TYPE robotStateMux = portMUX_INITIALIZER_UNLOCKED;
static RobotState_t robotState = ROBOT_IDLE;
static RoutePhase_t routePhase = ROUTE_TO_LOAD;
static WIFI_ManualCommand_t manualCommand;
static bool buttonFeedbackSeen;
static int64_t measurementStartUs = -1;
static int64_t phaseStartUs;
static uint8_t intersectionClearFrames;
static int64_t turnClearStartUs = -1;
static int16_t selectedTurnDeg;
static float payloadMassKg;

static void SetPayloadMassKg(float mass_kg);
static void SetRoutePhase(RoutePhase_t phase);
static void ProcessMeasurement(const SamplingManager_t *sample);
static void RunAutonomous(const SamplingManager_t *sample);
static uint32_t turnRequestId;
static void WaitForStart(bool button_start_requested);

void Operate_Init(void)
{
    Operate_SetState(ROBOT_IDLE);
    SetRoutePhase(ROUTE_TO_LOAD);
    measurementStartUs = -1;
    selectedTurnDeg = 0;
    SetPayloadMassKg(0.0f);
    manualCommand = (WIFI_ManualCommand_t){0};
    buttonFeedbackSeen = false;
    Controller_Init();
    (void)CameraService_RequestDefaultTurn(DEFAULT_TURN_DEG);
}

RobotState_t Operate_GetState(void)
{
    taskENTER_CRITICAL(&robotStateMux);
    const RobotState_t state = robotState;
    taskEXIT_CRITICAL(&robotStateMux);
    return state;
}

void Operate_SetState(RobotState_t newState)
{
    if (newState != ROBOT_RUNNING && turnRequestId != 0) {
        CameraService_CancelNextTurn(turnRequestId);
        turnRequestId = 0;
    }
    const int64_t now_us = esp_timer_get_time();
    taskENTER_CRITICAL(&robotStateMux);
    if (robotState != newState) {
        measurementStartUs = -1;
        phaseStartUs = now_us;
        intersectionClearFrames = 0U;
        turnClearStartUs = -1;
    }
    robotState = newState;
    taskEXIT_CRITICAL(&robotStateMux);
}

RoutePhase_t Operate_GetRoutePhase(void)
{
    taskENTER_CRITICAL(&robotStateMux);
    const RoutePhase_t phase = routePhase;
    taskEXIT_CRITICAL(&robotStateMux);
    return phase;
}

static void SetRoutePhase(RoutePhase_t phase)
{
    if (turnRequestId != 0) {
        CameraService_CancelNextTurn(turnRequestId);
        turnRequestId = 0;
    }
    const int64_t now_us = esp_timer_get_time();
    taskENTER_CRITICAL(&robotStateMux);
    routePhase = phase;
    phaseStartUs = now_us;
    intersectionClearFrames = 0U;
    turnClearStartUs = -1;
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

static void StopInState(RobotState_t state)
{
    Controller_Reset();
    Output_stopOutput();
    Operate_SetState(state);
}

static void StartRunning(void)
{
    const RobotState_t state = Operate_GetState();
    if (state == ROBOT_MEASURING || state == ROBOT_RUNNING) {
        return;
    }
    if (state == ROBOT_DONE) {
        SetRoutePhase(ROUTE_TO_LOAD);
        SetPayloadMassKg(0.0f);
        selectedTurnDeg = 0;
        Line_Reset();
    }
    Controller_Reset();
    Operate_SetState(ROBOT_RUNNING);
}

// A missing/invalid vector cannot confirm that an intersection has been passed.
static bool IntersectionCleared(const LineObservation_t *line)
{
    if (!line->frame_valid || !line->vector_valid || !line->intersections_valid ||
        line->intersections_present) {
        intersectionClearFrames = 0U;
        return false;
    }
    if (!line->intersections_new) return false;
    if (intersectionClearFrames < INTERSECTION_CLEAR_FRAMES) {
        intersectionClearFrames++;
    }
    return intersectionClearFrames >= INTERSECTION_CLEAR_FRAMES;
}

static bool TurnIntersectionCleared(const LineObservation_t *line)
{
    if (!line->frame_valid || !line->vector_valid || !line->intersections_valid ||
        line->intersections_present) {
        turnClearStartUs = -1;
        return false;
    }
    if (!line->intersections_new) return false;
    const int64_t now_us = line->intersection_observed_time_us;
    if (turnClearStartUs < 0) {
        turnClearStartUs = now_us;
    }
    return now_us - turnClearStartUs >= TURN_CLEAR_TIME_US;
}

static float DesiredVelocity(RoutePhase_t phase, int64_t elapsed_us)
{
    switch (phase) {
        case ROUTE_TO_LOAD:
            return elapsed_us < LOAD_DEFAULT_SPEED_TIME_US ? VELOCITY_DEFAULT : VELOCITY_LOW;
        case ROUTE_LEAVING_LOAD:
        case ROUTE_TO_TURN:
        case ROUTE_TURNING:
            return VELOCITY_AFTER_LOAD;
        case ROUTE_TO_DEST:
            if (elapsed_us < DEST_AFTER_LOAD_SPEED_TIME_US) {
                return VELOCITY_AFTER_LOAD;
            }
            if (elapsed_us < DEST_AFTER_LOAD_SPEED_TIME_US + DEST_DEFAULT_SPEED_TIME_US) {
                return VELOCITY_DEFAULT;
            }
            return VELOCITY_LOW;
        default:
            return 0.0f;
    }
}

static void RunAutonomous(const SamplingManager_t *sample)
{
    const LineObservation_t *line = &sample->line;
    const RoutePhase_t phase = Operate_GetRoutePhase();
    const int64_t elapsed_us = esp_timer_get_time() - phaseStartUs;
    const float stop_y_mm = TRACKING_POINT_Y_MM + OFFSET_STOP;

    // Evaluate only the phase active at entry; one frame cannot skip phases.
    switch (phase) {
        case ROUTE_TO_LOAD:
            if (line->intersections_valid && line->intersections_new) {
                for (uint8_t i = 0; i < line->intersection_count; i++) {
                    if (line->intersections[i].y_mm <= stop_y_mm) {
                        SetPayloadMassKg(0.0f);
                        StopInState(ROBOT_MEASURING);
                        return;
                    }
                }
            }
            break;
        case ROUTE_LEAVING_LOAD:
            if (turnRequestId != 0) {
                const esp_err_t result = CameraService_GetNextTurnResult(turnRequestId);
                if (result == ESP_OK) {
                    SetRoutePhase(ROUTE_TO_TURN);
                } else if (result != ESP_ERR_NOT_FINISHED) {
                    StopInState(ROBOT_ERROR);
                    return;
                }
            } else if (IntersectionCleared(line)) {
                // Enqueue once. The mission advances only after the camera ACK.
                if (CameraService_RequestNextTurn(selectedTurnDeg, &turnRequestId) != ESP_OK) {
                    StopInState(ROBOT_ERROR);
                    return;
                }
            }
            break;
        case ROUTE_TO_TURN:
            if (line->intersections_valid && line->intersections_new &&
                line->intersections_present) {
                SetRoutePhase(ROUTE_TURNING);
            }
            break;
        case ROUTE_TURNING:
            if (TurnIntersectionCleared(line)) {
                SetRoutePhase(ROUTE_TO_DEST);
            }
            break;
        case ROUTE_TO_DEST:
            if (line->frame_new && line->vector_valid && line->vector.y1_mm < stop_y_mm) {
                StopInState(ROBOT_DONE);
                return;
            }
            break;
        default:
            StopInState(ROBOT_ERROR);
            return;
    }

    if (!line->line_detected) {
        StopInState(ROBOT_ERROR);
        return;
    }
    Controller_SetDVelocity(DesiredVelocity(phase, elapsed_us));
    const Control_t control = Controller_update(line->error.delta_x, line->error.delta_angle);
    Output_setSpeed(control.v_c_rpm);
    Output_setAngle(control.angle_c_ddegrees);
}

void Operate_Run(void)
{
    float k2, k3;
    if (WIFI_TakeControllerGains(&k2, &k3)) {
        (void)Controller_SetGains(k2, k3);
    }
    bool lamp_on;
    if (WIFI_TakeLampCommand(&lamp_on)) {
        (void)CameraService_RequestLamp(lamp_on);
    }
    SamplingManager_t sample;
    Sampling_getSample(&sample);
    const bool button_pressed = sample.feedback.Fb_button_pressed != 0U;
    const bool button_start_requested = button_pressed && !buttonFeedbackSeen;
    buttonFeedbackSeen = button_pressed;
    Output_setStateUpdated(button_pressed ? 1U : 0U);
    if (WIFI_TakeResetRequest()) {
        (void)WIFI_TakeStartRequest();
        WIFI_ManualCommand_t discardedCommand;
        WIFI_GetManualCommand(&discardedCommand);
        Line_Reset();
        SetRoutePhase(ROUTE_TO_LOAD);
        SetPayloadMassKg(0.0f);
        selectedTurnDeg = 0;
        StopInState(ROBOT_IDLE);
        return;
    }
    if (WIFI_TakeStartRequest()) {
        StartRunning();
    }
    if (WIFI_GetManualCommand(&manualCommand)) {
        Operate_SetState(ROBOT_MANUAL);
    }

    switch (Operate_GetState()) {
        case ROBOT_RUNNING:
            RunAutonomous(&sample);
            break;
        case ROBOT_MANUAL: {
            if (!WIFI_IsClientConnected()) {
                StopInState(ROBOT_IDLE);
                break;
            }
            const uint16_t speed_rpm = (uint16_t)(
                Robot_MpsToMotorRpm(manualCommand.velocity_mps) + 0.5f);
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
            ProcessMeasurement(&sample);
            break;
        case ROBOT_PAUSED:
        default:
            Output_stopOutput();
            break;
    }
}

static void ProcessMeasurement(const SamplingManager_t *sample)
{
    const int32_t adc_raw = sample->wsensor_adc;
    if (adc_raw <= (int32_t)LOAD_PRESENT_ADC_THRESHOLD) {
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

    const float mass_kg = adc_raw > LOAD_2KG_ADC_THRESHOLD ? 2.0f : 1.0f;
    selectedTurnDeg = mass_kg == 1.0f ? 60 : -60;
    SetPayloadMassKg(mass_kg);
    Controller_Reset();
    SetRoutePhase(ROUTE_LEAVING_LOAD);
    Operate_SetState(ROBOT_RUNNING);
}

static void WaitForStart(bool button_start_requested)
{
    Output_stopOutput();
    if (button_start_requested) {
        StartRunning();
    }
}
