#include "telemetry.h"
#include "sampling_manager.h"
#include "robot_model.h"
#include "operate.h"
#include "wifi_interface.h"
#include "esp_timer.h"
#include "line_tracking_config.h"
#include "controller.h"


esp_err_t Telemetry_Update(void)
{
    SamplingManager_t sample;
    Sampling_getSample(&sample);

    const int64_t camera_age_us = esp_timer_get_time() - sample.camera_sample_time_us;
    const bool camera_fresh = sample.camera_sample_time_us > 0 &&
        camera_age_us >= 0 && camera_age_us <= LINE_SAMPLE_MAX_AGE_US;
    const ControllerGains_t gains = Controller_GetGains();

    const WIFI_Telemetry_t telemetry = {
        .velocity_mps = Robot_MotorRpmToMps(sample.feedback.Fb_speed_meassured_rpm),
        .motor_speed_rpm = sample.feedback.Fb_speed_meassured_rpm,
        .displacement_mm = sample.feedback.Fb_displacement_meassured_mm,
        .payload_mass_kg = Operate_GetPayloadMassKg(),
        .wsensor_adc = sample.wsensor_adc,
        .camera_lamp_on = sample.camera_lamp_on,
        .line_error_mm = sample.line.error.delta_x,
        .controller_k2 = gains.k2,
        .controller_k3 = gains.k3,
        .line_detected = camera_fresh && sample.line.line_detected,
        .state = (WIFI_RobotState_t)Operate_GetState(),
        .line_vector = {
            .valid = camera_fresh && sample.line.vector_valid && sample.line.line_detected,
            .x0 = sample.line.vector.x0_mm,
            .y0 = sample.line.vector.y0_mm,
            .x1 = sample.line.vector.x1_mm,
            .y1 = sample.line.vector.y1_mm,
            .index = sample.line.vector.index
        }
    };
    return WIFI_UpdateTelemetry(&telemetry);
}
