#include "samping_manager.h"
#include "line_tracking.h"
#include "slaveunit_interface.h"

#include "wifi_interface.h"
#include "robot.h"

#include <math.h>
#include "freertos/FreeRTOS.h"

#define DEG_TO_RAD (M_PI / 180.0f)

SamplingManager_t sample;
static portMUX_TYPE sample_mux = portMUX_INITIALIZER_UNLOCKED;

void Sampling_Init(void){
    Line_Init();
}

void Sampling_updateSample(void){
    Error_t error;
    FeedbackData_t slave_fb;
    Line_getError(&error);
    if(!Line_isLineDetected()){
        Robot_SetState(ROBOT_ERROR);
        return;
    }
    Slave_getFeedback(&slave_fb);
    float velocity_d =
        slave_fb.Fb_speed_meassured_rpm * WHEEL_DIAMETER / (60 * RATIO);

    portENTER_CRITICAL(&sample_mux);
    float current_angle = sample.current_angle;
    portEXIT_CRITICAL(&sample_mux);

    float omega_d =
        velocity_d * tanf(current_angle * DEG_TO_RAD) / MODEL_L_DISTANCE;

    portENTER_CRITICAL(&sample_mux);
    sample.e2 = error.delta_x;
    sample.e3 = error.delta_angle;
    sample.velocity_d = velocity_d;
    sample.omega_d = omega_d;
    portEXIT_CRITICAL(&sample_mux);
}

void Sampling_getSample(SamplingManager_t *sample_out){
    portENTER_CRITICAL(&sample_mux);
    *sample_out = sample;
    portEXIT_CRITICAL(&sample_mux);
}

esp_err_t Sampling_sendStatus(void){
    SamplingManager_t current_sample;
    Sampling_getSample(&current_sample);

    FeedbackData_t feedback;
    Slave_getFeedback(&feedback);

    WIFI_Telemetry_t telemetry;
    telemetry.velocity_mps =
        (float)feedback.Fb_speed_meassured_rpm *
        ((float)M_PI * WHEEL_DIAMETER) /
        (60.0f * RATIO * 1000.0f);
    telemetry.state = Robot_GetState();
    telemetry.line_error_mm = current_sample.e2;
    telemetry.line_detected = Line_isLineDetected();
    telemetry.payload_mass_kg = 0;
    return WIFI_UpdateTelemetry(&telemetry);
}

