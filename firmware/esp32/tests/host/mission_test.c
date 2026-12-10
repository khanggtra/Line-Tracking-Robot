#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "operate.h"
#include "operate_config.h"
#include "sampling_manager.h"
#include "telemetry.h"
#include "wifi_interface.h"
#include "line_tracking.h"
#include "controller.h"
#include "velocity_ramp.h"
#include "output.h"
#include "slaveunit_interface.h"
#include "camera_service.h"
#include "line_tracking_config.h"
#include "wsensor.h"

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL line %d: %s (state=%d phase=%d time=%lld)\n", \
            __LINE__, #condition, Operate_GetState(), Operate_GetRoutePhase(), \
            (long long)now_us); exit(1); \
} } while (0)

static int64_t now_us;
static int32_t adc_raw;
static CamFeature_t camera_frame;
static esp_err_t camera_result;
static esp_err_t turn_result;
static esp_err_t lamp_result;
static int8_t lamp_state;
static bool lamp_requested;
static bool lamp_on;
static unsigned int lamp_calls;
static int16_t next_turn;
static unsigned int turn_calls;
static bool start_requested;
static bool reset_requested;
static bool manual_requested;
static bool connected;
static FeedbackData_t feedback;
static CommandData_t command;
static WIFI_Telemetry_t telemetry;
static CameraServiceSnapshot_t camera_snapshot;
static uint32_t turn_request_id;
static bool freeze_camera;
static bool gains_pending;
static float pending_k2, pending_k3;

int64_t esp_timer_get_time(void) { return now_us; }
esp_err_t CameraService_RequestLamp(bool on) {
    lamp_calls++;
    lamp_state = lamp_result == ESP_OK ? (int8_t)on : -1;
    return lamp_result;
}
void CameraService_GetSnapshot(CameraServiceSnapshot_t *out) { *out = camera_snapshot; }
void CameraService_SetIntersectionTracking(bool enabled) { (void)enabled; }
esp_err_t CameraService_RequestDefaultTurn(int16_t angle) { (void)angle; return ESP_OK; }
esp_err_t CameraService_RequestNextTurn(int16_t angle, uint32_t *id) {
    next_turn = angle;
    turn_calls++;
    *id = ++turn_request_id;
    return ESP_OK;
}
esp_err_t CameraService_GetNextTurnResult(uint32_t id) { (void)id; return turn_result; }
void CameraService_CancelNextTurn(uint32_t id) { (void)id; }

static void Capture(void)
{
    camera_snapshot.lamp_state = lamp_state;
    camera_snapshot.frame_status = camera_result;
    if (camera_result != ESP_OK || freeze_camera) return;
    camera_snapshot.main_features = camera_frame;
    camera_snapshot.frame_time_us = now_us;
    camera_snapshot.frame_sequence++;
    camera_snapshot.intersection_features = camera_frame;
    camera_snapshot.intersection_time_us = now_us;
    camera_snapshot.intersection_sequence++;
}
esp_err_t Slave_Init(void) { return ESP_OK; }
void Slave_getFeedback(FeedbackData_t *output) { *output = feedback; }
esp_err_t Slave_Exchange(const CommandData_t *input) { command = *input; return ESP_OK; }
esp_err_t WS_Init(void) { return ESP_OK; }
esp_err_t WS_GetADC(uint16_t *adc) {
    if (adc_raw < 0) return ESP_FAIL;
    *adc = (uint16_t)adc_raw;
    return ESP_OK;
}
bool WIFI_TakeStartRequest(void) {
    const bool pending = start_requested;
    start_requested = false;
    return pending;
}
bool WIFI_TakeResetRequest(void) {
    const bool pending = reset_requested;
    reset_requested = false;
    return pending;
}
bool WIFI_GetManualCommand(WIFI_ManualCommand_t *output) {
    if (!manual_requested) return false;
    manual_requested = false;
    *output = (WIFI_ManualCommand_t){.velocity_mps = 0.25f, .angle_ddegrees = 10};
    return true;
}
bool WIFI_IsClientConnected(void) { return connected; }
bool WIFI_TakeControllerGains(float *k2, float *k3) {
    if (!gains_pending) return false;
    gains_pending = false;
    *k2 = pending_k2; *k3 = pending_k3;
    return true;
}
bool WIFI_TakeLampCommand(bool *on) {
    if (!lamp_requested) return false;
    *on = lamp_on;
    lamp_requested = false;
    return true;
}
esp_err_t WIFI_UpdateTelemetry(const WIFI_Telemetry_t *input) {
    telemetry = *input;
    return ESP_OK;
}

static void Frame(int intersection_y, bool has_vector, uint8_t p1_y)
{
    camera_frame = (CamFeature_t){0};
    camera_frame.numVectors = has_vector ? 1U : 0U;
    camera_frame.vectors[0] = (Vector_t){
        .m_x0 = 39, .m_y0 = 50, .m_x1 = 39, .m_y1 = p1_y, .m_index = 7
    };
    if (intersection_y >= 0) {
        camera_frame.vectors[0].m_flags = CAMERA_VECTOR_FLAG_INTERSECTION_PRESENT;
        camera_frame.numIntersections = 1;
        camera_frame.intersections[0] = (Intersection_t){
            .m_x = 39, .m_y = (uint8_t)intersection_y, .m_n = 3
        };
    }
}

static void Initialize(void)
{
    now_us = 1000000;
    adc_raw = 0;
    camera_result = ESP_OK;
    camera_snapshot = (CameraServiceSnapshot_t){0};
    lamp_state = 0;
    freeze_camera = false;
    gains_pending = false;
    turn_result = ESP_OK;
    lamp_result = ESP_OK;
    lamp_requested = false;
    lamp_calls = 0;
    next_turn = 0;
    turn_calls = 0;
    start_requested = reset_requested = manual_requested = false;
    connected = true;
    feedback = (FeedbackData_t){0};
    command = (CommandData_t){0};
    Frame(-1, true, 0);
    Sampling_Init();
    Operate_Init();
    Output_Init();
}

static void CycleAt(int64_t time_us)
{
    now_us = time_us;
    Capture();
    Sampling_updateSample(Operate_GetRoutePhase() != ROUTE_TO_DEST);
    Operate_Run();
    Output_runOutput();
}

static void Tick(void) { CycleAt(now_us + 20000); }
static void Ticks(unsigned int count) { while (count--) Tick(); }
static void Stopped(RobotState_t state)
{
    CHECK(Operate_GetState() == state);
    CHECK(command.Cmd_speed_reference_rpm == 0);
    CHECK(command.Cmd_angle_reference_ddeg == 0);
}
static void Velocity(float expected)
{
    CHECK(fabsf(VelocityRamp_GetVelocity() - expected) < 0.00001f);
    if (expected > 0.0f) CHECK(command.Cmd_speed_reference_rpm > 0);
}

static void ReachLoad(void)
{
    Initialize();
    start_requested = true;
    Tick();
    Frame(32, false, 0);
    Tick();
    Stopped(ROBOT_MEASURING);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
}

static void ConfirmLoad(int32_t adc)
{
    adc_raw = adc;
    Tick();
    CycleAt(now_us + LOAD_CONFIRM_TIME_US - 1);
    Stopped(ROBOT_MEASURING);
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    CHECK(Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD);
    CHECK(turn_calls == 0);
}

static void ReachTurning(int32_t adc)
{
    ReachLoad();
    ConfirmLoad(adc);
    Frame(32, true, 31);
    Ticks(4);
    CHECK(Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD);
    Frame(-1, true, 31);
    Ticks(INTERSECTION_CLEAR_FRAMES);
    Tick(); // The queued turn's ACK is observed on a later control cycle.
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_TURN);
    CHECK(turn_calls == 1);
    Ticks(5);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_TURN);
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    Frame(10, true, 31);
    Tick();
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    CHECK(Operate_GetState() == ROBOT_RUNNING);
}

static void FinishTurn(void)
{
    Tick();
    const int64_t first_clear_frame_us = now_us;
    CycleAt(first_clear_frame_us + TURN_CLEAR_TIME_US - 1);
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    CycleAt(first_clear_frame_us + TURN_CLEAR_TIME_US);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_DEST);
    CHECK(Operate_GetState() == ROBOT_RUNNING);
}

static void ReachDestination(void)
{
    ReachTurning(2000);
    Frame(-1, true, 0);
    FinishTurn();
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_DEST);
    CHECK(Operate_GetState() == ROBOT_RUNNING);
}

static void TestInactiveModes(void)
{
    Initialize();
    Frame(32, true, 31);
    Ticks(10);
    Stopped(ROBOT_IDLE);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
    manual_requested = true;
    Tick();
    CHECK(Operate_GetState() == ROBOT_MANUAL);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
    CHECK(command.Cmd_speed_reference_rpm > 0);
    Operate_SetState(ROBOT_PAUSED);
    Ticks(5);
    Stopped(ROBOT_PAUSED);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
    puts("PASS: sampling in IDLE, MANUAL and PAUSED never advances the mission");
}

static void TestLoadSpeedAndArrival(void)
{
    Initialize();
    Frame(10, true, 31);
    Tick();
    start_requested = true;
    Tick();
    const int64_t start = now_us;
    CycleAt(start + 200000);
    Velocity(VELOCITY_RAMP_ACCELERATION_MPS2 * 0.2f);
    CycleAt(start + 1500000);
    Velocity(VELOCITY_DEFAULT);
    start_requested = true;
    Tick();
    Velocity(VELOCITY_DEFAULT);
    CycleAt(start + LOAD_DEFAULT_SPEED_TIME_US - 1);
    Velocity(VELOCITY_DEFAULT);
    CycleAt(start + LOAD_DEFAULT_SPEED_TIME_US);
    Velocity(VELOCITY_DEFAULT);
    CycleAt(start + LOAD_DEFAULT_SPEED_TIME_US + 200000);
    Velocity(fmaxf(VELOCITY_LOW, VELOCITY_DEFAULT - VELOCITY_RAMP_DECELERATION_MPS2 * 0.2f));
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
    Frame(32, false, 31);
    Tick();
    Stopped(ROBOT_MEASURING);
    CHECK(VelocityRamp_GetVelocity() == 0.0f);
    puts("PASS: visible LOAD does not override its speed schedule; repeated START preserves the ramp; arrival stops without a vector");
}

static void TestMeasurementAndTurns(void)
{
    const int32_t values[] = {2000, LOAD_2KG_ADC_THRESHOLD, LOAD_2KG_ADC_THRESHOLD + 1};
    for (unsigned int i = 0; i < sizeof(values)/sizeof(values[0]); i++) {
        ReachTurning(values[i]);
        const bool heavy = values[i] > LOAD_2KG_ADC_THRESHOLD;
        CHECK(next_turn == (heavy ? -60 : 60));
        CHECK(Operate_GetPayloadMassKg() == (heavy ? 2.0f : 1.0f));
        CHECK(turn_calls == 1);
        Frame(-1, true, 31);
        FinishTurn();
        CHECK(Operate_GetRoutePhase() == ROUTE_TO_DEST);
        CHECK(Operate_GetState() == ROBOT_RUNNING);
        Tick();
        Stopped(ROBOT_DONE);
        Frame(-1, true, 0);
        Tick();
        Stopped(ROBOT_DONE);
    }
    ReachLoad();
    adc_raw = 2000;
    Tick();
    CycleAt(now_us + LOAD_CONFIRM_TIME_US - 20000);
    adc_raw = -1;
    Tick();
    adc_raw = 2000;
    Tick();
    Stopped(ROBOT_MEASURING);
    CycleAt(now_us + LOAD_CONFIRM_TIME_US - 1);
    Stopped(ROBOT_MEASURING);
    CHECK(turn_calls == 0);
    puts("PASS: continuous measurement and ADC boundary select the correct next turn; DONE only follows a later TO_DEST sample");
}

static void TestIntersectionClearance(void)
{
    ReachLoad();
    ConfirmLoad(2000);
    Frame(-1, true, 0);
    Ticks(INTERSECTION_CLEAR_FRAMES - 1);
    CHECK(Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD);
    Frame(32, true, 0);
    Tick();
    Frame(-1, true, 0);
    Ticks(INTERSECTION_CLEAR_FRAMES - 1);
    CHECK(Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD);
    Tick();
    Tick(); // Wait for the turn ACK.
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_TURN);
    Frame(10, true, 0);
    Tick();
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    CycleAt(now_us + TURN_CLEAR_TIME_US + 1);
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    Frame(-1, false, 31);
    Tick();
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    Frame(-1, true, 0);
    Tick();
    const int64_t first_clear_frame_us = now_us;
    Ticks(INTERSECTION_CLEAR_FRAMES);
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    CycleAt(first_clear_frame_us + TURN_CLEAR_TIME_US - 1);
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    Frame(10, true, 0);
    Tick();
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    Frame(-1, true, 0);
    Tick();
    CycleAt(now_us + TURN_CLEAR_TIME_US - 20000);
    Frame(-1, false, 31);
    Tick();
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    Frame(-1, true, 0);
    FinishTurn();
    puts("PASS: leaving LOAD keeps its frame filter; TURNING needs 5 seconds of valid clear frames and restarts on interruption");
}

static void TestTurnTimerRestart(void)
{
    ReachTurning(2000);
    Frame(-1, true, 0);
    Tick();
    CycleAt(now_us + 3000000);
    Operate_SetState(ROBOT_PAUSED);
    CycleAt(now_us + TURN_CLEAR_TIME_US);
    Stopped(ROBOT_PAUSED);
    start_requested = true;
    Tick();
    const int64_t resumed_us = now_us;
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    CycleAt(resumed_us + TURN_CLEAR_TIME_US - 1);
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);

    camera_result = ESP_FAIL;
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    Ticks((unsigned int)(LINE_SAMPLE_MAX_AGE_US / 20000));
    Stopped(ROBOT_ERROR);
    camera_result = ESP_OK;
    start_requested = true;
    Tick();
    const int64_t restarted_us = now_us;
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    CycleAt(restarted_us + TURN_CLEAR_TIME_US - 1);
    CHECK(Operate_GetRoutePhase() == ROUTE_TURNING);
    CycleAt(restarted_us + TURN_CLEAR_TIME_US);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_DEST);
    puts("PASS: pause or camera error clears the turn timer before resuming");
}

static void TestDestinationSpeedAndStop(void)
{
    ReachDestination();
    const int64_t entered = now_us;
    CycleAt(entered + 1000000);
    Velocity(VELOCITY_AFTER_LOAD);
    CycleAt(entered + DEST_AFTER_LOAD_SPEED_TIME_US - 1);
    Velocity(VELOCITY_AFTER_LOAD);
    CycleAt(entered + DEST_AFTER_LOAD_SPEED_TIME_US);
    Velocity(VELOCITY_AFTER_LOAD);
    CycleAt(entered + DEST_AFTER_LOAD_SPEED_TIME_US + 1000000);
    Velocity(VELOCITY_DEFAULT);
    CycleAt(entered + DEST_AFTER_LOAD_SPEED_TIME_US + DEST_DEFAULT_SPEED_TIME_US);
    Velocity(VELOCITY_DEFAULT);
    CycleAt(entered + DEST_AFTER_LOAD_SPEED_TIME_US + DEST_DEFAULT_SPEED_TIME_US + 200000);
    Velocity(fmaxf(VELOCITY_LOW, VELOCITY_DEFAULT - VELOCITY_RAMP_DECELERATION_MPS2 * 0.2f));
    CycleAt(entered + DEST_AFTER_LOAD_SPEED_TIME_US + DEST_DEFAULT_SPEED_TIME_US + 1000000);
    Velocity(VELOCITY_LOW);
    Frame(-1, true, 30);
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    Frame(-1, true, 31);
    Tick();
    Stopped(ROBOT_DONE);
    start_requested = true;
    Frame(-1, true, 0);
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
    CHECK(Operate_GetPayloadMassKg() == 0.0f);
    reset_requested = start_requested = manual_requested = true;
    Tick();
    Stopped(ROBOT_IDLE);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
    CHECK(!reset_requested && !start_requested && !manual_requested);
    Tick();
    Stopped(ROBOT_IDLE);
    puts("PASS: destination speed boundaries, converted P1 stop, new mission and reset remain correct");
}

static void TestErrorsAndTelemetry(void)
{
    ReachLoad();
    ConfirmLoad(2000);
    turn_result = ESP_FAIL;
    Frame(-1, true, 0);
    Ticks(INTERSECTION_CLEAR_FRAMES);
    Tick(); // Observe failed ACK rather than treating enqueue as transmission.
    Stopped(ROBOT_ERROR);
    CHECK(Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD);
    ReachDestination();
    camera_result = ESP_FAIL;
    Frame(-1, true, 31);
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    Ticks((unsigned int)(LINE_SAMPLE_MAX_AGE_US / 20000));
    Stopped(ROBOT_ERROR);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_DEST);
    Initialize();
    feedback.Fb_speed_meassured_rpm = 600;
    feedback.Fb_displacement_meassured_mm = 1234;
    adc_raw = 2000;
    Frame(10, true, 0);
    Tick();
    CHECK(Telemetry_Update() == ESP_OK);
    CHECK(fabsf(telemetry.velocity_mps - 0.5012268f) < 0.00001f);
    CHECK(telemetry.motor_speed_rpm == 600 && telemetry.displacement_mm == 1234);
    CHECK(telemetry.line_detected && telemetry.line_vector.valid);
    CHECK(telemetry.line_vector.index == 7 && telemetry.wsensor_adc == 2000);
    puts("PASS: turn/camera errors stop safely; Wi-Fi velocity, ADC and vector telemetry survive the refactor");
}

static void TestSnapshotTelemetry(void)
{
    Initialize();
    feedback = (FeedbackData_t){
        .Fb_speed_meassured_rpm = 600,
        .Fb_displacement_meassured_mm = 4321,
        .Fb_button_pressed = 1
    };
    adc_raw = 2000;
    Capture();
    Sampling_updateSample(true);

    // Live feedback changes must not mix with an already published sample.
    feedback.Fb_speed_meassured_rpm = -600;
    feedback.Fb_displacement_meassured_mm = 1234;
    CHECK(Telemetry_Update() == ESP_OK);
    CHECK(telemetry.motor_speed_rpm == 600 && telemetry.displacement_mm == 4321);
    CHECK(fabsf(telemetry.velocity_mps - 0.5012268f) < 0.00001f);

    now_us += 500001;
    CHECK(Telemetry_Update() == ESP_OK);
    CHECK(!telemetry.line_detected && !telemetry.line_vector.valid);

    adc_raw = -1;
    Capture();
    Sampling_updateSample(false);
    CHECK(Telemetry_Update() == ESP_OK);
    CHECK(telemetry.motor_speed_rpm == -600 && telemetry.displacement_mm == 1234);
    CHECK(fabsf(telemetry.velocity_mps + 0.5012268f) < 0.00001f);
    CHECK(telemetry.wsensor_adc == -1 && telemetry.line_vector.valid);

    feedback.Fb_speed_meassured_rpm = 0;
    Sampling_updateSample(false);
    CHECK(Telemetry_Update() == ESP_OK);
    CHECK(telemetry.velocity_mps == 0.0f);
    puts("PASS: telemetry uses one sensor snapshot, expires old camera frames and preserves signed velocity");
}

static void TestLampControl(void)
{
    Initialize();
    lamp_requested = lamp_on = true;
    Tick();
    Stopped(ROBOT_IDLE);
    CHECK(lamp_calls == 1 && lamp_state == 1 && !lamp_requested);
    Tick();
    CHECK(lamp_calls == 1);
    CHECK(Telemetry_Update() == ESP_OK && telemetry.camera_lamp_on == 1);

    start_requested = true;
    Tick();
    const int64_t start = now_us;
    CycleAt(start + 200000);
    Velocity(VELOCITY_RAMP_ACCELERATION_MPS2 * 0.2f);
    lamp_on = false;
    lamp_requested = true;
    CycleAt(start + 400000);
    Velocity(VELOCITY_RAMP_ACCELERATION_MPS2 * 0.4f);
    CHECK(Operate_GetState() == ROBOT_RUNNING && lamp_state == 0);
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_LOAD);
    Tick();
    CHECK(Telemetry_Update() == ESP_OK && telemetry.camera_lamp_on == 0);

    lamp_result = ESP_FAIL;
    lamp_on = lamp_requested = true;
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING && lamp_state == -1);
    Tick();
    CHECK(Telemetry_Update() == ESP_OK && telemetry.camera_lamp_on == -1);
    puts("PASS: lamp toggles once, reports acknowledged state and preserves mission/ramp on errors");
}

static void TestCachedFramesAndTurnAck(void)
{
    ReachLoad();
    ConfirmLoad(2000);
    Frame(-1, true, 0);
    Tick();
    freeze_camera = true;
    Ticks(INTERSECTION_CLEAR_FRAMES);
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    CHECK(Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD && turn_calls == 0);
    freeze_camera = false;
    // An intersection presence flag with no fresh coordinates is not clear.
    camera_frame.vectors[0].m_flags = CAMERA_VECTOR_FLAG_INTERSECTION_PRESENT;
    Tick();
    Frame(-1, true, 0);
    turn_result = ESP_ERR_NOT_FINISHED;
    Ticks(INTERSECTION_CLEAR_FRAMES);
    CHECK(turn_calls == 1 && Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD);
    Ticks(3);
    CHECK(turn_calls == 1 && Operate_GetRoutePhase() == ROUTE_LEAVING_LOAD);
    turn_result = ESP_OK;
    Tick();
    CHECK(Operate_GetRoutePhase() == ROUTE_TO_TURN);
    camera_result = ESP_ERR_NOT_FINISHED;
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    camera_result = ESP_OK;
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    puts("PASS: cached frames cannot clear a junction; BUSY is tolerated and turn phase waits for ACK");
}

static void TestControllerTuning(void)
{
    Initialize();
    gains_pending = true; pending_k2 = 85.5f; pending_k3 = 0.35f;
    Tick();
    Stopped(ROBOT_IDLE);
    ControllerGains_t gains = Controller_GetGains();
    CHECK(gains.k2 == pending_k2 && gains.k3 == pending_k3 && !gains_pending);
    CHECK(Telemetry_Update() == ESP_OK);
    CHECK(telemetry.controller_k2 == gains.k2 && telemetry.controller_k3 == gains.k3);
    reset_requested = true;
    Tick();
    gains = Controller_GetGains();
    CHECK(gains.k2 == 85.5f && gains.k3 == 0.35f);
    start_requested = true;
    Tick();
    Ticks(5);
    const float before = VelocityRamp_GetVelocity();
    gains_pending = true; pending_k2 = 35; pending_k3 = 0.8f;
    Tick();
    CHECK(Operate_GetState() == ROBOT_RUNNING);
    CHECK(VelocityRamp_GetVelocity() > before);
    gains = Controller_GetGains();
    CHECK(gains.k2 == 35 && gains.k3 == 0.8f);
    manual_requested = true;
    gains_pending = true; pending_k2 = 0; pending_k3 = 1;
    Tick();
    CHECK(Operate_GetState() == ROBOT_MANUAL);
    gains = Controller_GetGains();
    CHECK(gains.k2 == 0 && gains.k3 == 1);
    Initialize();
    gains = Controller_GetGains();
    CHECK(gains.k2 == CONTROLLER_DEFAULT_K2 && gains.k3 == CONTROLLER_DEFAULT_K3);
    puts("PASS: TUNE applies during idle/auto/manual, reports active gains and survives mission RESET without restarting ramp");
}

int main(void)
{
    TestInactiveModes();
    TestLoadSpeedAndArrival();
    TestMeasurementAndTurns();
    TestIntersectionClearance();
    TestTurnTimerRestart();
    TestDestinationSpeedAndStop();
    TestErrorsAndTelemetry();
    TestSnapshotTelemetry();
    TestLampControl();
    TestCachedFramesAndTurnAck();
    TestControllerTuning();
    puts("All mission integration tests passed.");
    return 0;
}
