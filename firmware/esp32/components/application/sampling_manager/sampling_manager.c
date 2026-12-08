#include "sampling_manager.h"
#include "line_tracking.h"
#include "slaveunit_interface.h"
#include "wsensor.h"

#include "wifi_interface.h"
#include "operate.h"

#include <math.h>
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#define DEG_TO_RAD (M_PI / 180.0f)
#define CAMERA_SAMPLE_MAX_AGE_US 500000LL

static const char *TAG = "SAMPLING";
SamplingManager_t sample = {.wsensor_adc = -1};
static portMUX_TYPE sample_mux = portMUX_INITIALIZER_UNLOCKED;

static float MotorRpmToMps(int16_t motor_rpm)
{
    const float wheel_circumference_m = (float)M_PI * WHEEL_DIAMETER / 1000.0f;
    return (float)motor_rpm * wheel_circumference_m /
           (60.0f * MOTOR2WHEEL_RATIO);
}

void Sampling_Init(void){
    Line_Init();
    const esp_err_t err = WS_Init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Weight sensor initialization failed: %s", esp_err_to_name(err));
    }
}

void Sampling_updateSample(void){
    SamplingManager_t previous_sample;
    Sampling_getSample(&previous_sample);
    Error_t error = {
        .delta_x = previous_sample.e2,
        .delta_angle = previous_sample.e3
    };
    FeedbackData_t slave_fb;
    LineVectorMM_t vector_mm = {0};
    Line_getError(&error);
    const bool vector_valid = Line_getVectorMM(&vector_mm);
    const int64_t camera_sample_time_us = esp_timer_get_time();
    const bool line_detected = Line_isLineDetected();
    WIFI_LineVector_t line_vector = {0};
    if (line_detected && vector_valid) {
        line_vector.valid = true;
        line_vector.x0 = vector_mm.x0_mm;
        line_vector.y0 = vector_mm.y0_mm;
        line_vector.x1 = vector_mm.x1_mm;
        line_vector.y1 = vector_mm.y1_mm;
        line_vector.index = vector_mm.index;
    }
    Slave_getFeedback(&slave_fb);
    const float velocity = MotorRpmToMps(slave_fb.Fb_speed_meassured_rpm);
    uint16_t adc_raw;
    const esp_err_t adc_err = WS_GetADC(&adc_raw);

    portENTER_CRITICAL(&sample_mux);
    sample.e2 = error.delta_x;
    sample.e3 = error.delta_angle;
    sample.velocity = velocity;
    sample.wsensor_adc = adc_err == ESP_OK ? (int32_t)adc_raw : -1;
    sample.line_detected = line_detected;
    sample.line_vector = line_vector;
    sample.camera_sample_time_us = camera_sample_time_us;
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

    WIFI_Telemetry_t telemetry = {0};
    telemetry.velocity_mps = MotorRpmToMps(feedback.Fb_speed_meassured_rpm);
    telemetry.motor_speed_rpm = feedback.Fb_speed_meassured_rpm;
    telemetry.displacement_mm = feedback.Fb_displacement_meassured_mm;
    telemetry.state = (WIFI_RobotState_t)Operate_GetState();
    telemetry.line_error_mm = current_sample.e2;
    const int64_t camera_sample_age_us =
        esp_timer_get_time() - current_sample.camera_sample_time_us;
    const bool camera_sample_fresh =
        current_sample.camera_sample_time_us > 0 &&
        camera_sample_age_us >= 0 &&
        camera_sample_age_us <= CAMERA_SAMPLE_MAX_AGE_US;
    telemetry.line_detected = camera_sample_fresh && current_sample.line_detected;
    telemetry.line_vector = current_sample.line_vector;
    telemetry.line_vector.valid = camera_sample_fresh && telemetry.line_vector.valid;
    telemetry.payload_mass_kg = Operate_GetPayloadMassKg();
    telemetry.wsensor_adc = current_sample.wsensor_adc;
    return WIFI_UpdateTelemetry(&telemetry);
}

