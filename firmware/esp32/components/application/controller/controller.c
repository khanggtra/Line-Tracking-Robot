#include "controller.h"
#include "sampling_manager.h"
#include "velocity_ramp.h"

#include <math.h>

Control_t control_signal;

static const float desired_omega_radps = 0.0f;

// DA2.xlsx measures radii down to 197.25895 mm; round up into that range.
static const float minimum_turning_radius_mm = 100.0f;
// appro2.m fits the steering-to-servo model over [-30, 30] degrees.
static const float steering_calibration_limit_deg = 60.0f;
// Match the mechanical limits enforced by STM32's rcservo_driver.h.
static const float servo_angle_limit_deg = 40.0f;

void Controller_Init(void){
    Controller_Reset();
    Controller_SetDVelocity(VELOCITY_DEFAULT);
}
static float omg2deg(float velocity_mmps, float omega);

Control_t Controller_update(void){
    SamplingManager_t sample;
    Sampling_getSample(&sample);

    if (!isfinite(sample.e2) || !isfinite(sample.e3)) {
        Controller_Reset();
        return control_signal;
    }
    const float desired_velocity_mps = VelocityRamp_GetVelocity();
    // Sampling publishes lateral error in mm; the controller uses SI units.
    const float lateral_error_m = sample.e2 / 1000.0f;
    float v_c_mps = desired_velocity_mps * cosf(sample.e3);
    float omega_c = desired_omega_radps
                  + LYAPUNOV_CONTROLLER_K2 * desired_velocity_mps * lateral_error_m
                  + LYAPUNOV_CONTROLLER_K3 * sinf(sample.e3);
    float wheel_diameter_m = WHEEL_DIAMETER / 1000.0f;
    float motor_rpm = v_c_mps * 60.0f * MOTOR2WHEEL_RATIO /
                      (M_PI * wheel_diameter_m);

    // The unsigned speed reference cannot represent reverse motion.
    if (!isfinite(motor_rpm) || !isfinite(omega_c)) {
        Controller_Reset();
        return control_signal;
    }
    if (motor_rpm <= 0.0f) {
        // Zero is valid at ramp startup; preserve its target and time base.
        control_signal = (Control_t){0};
        return control_signal;
    }
    if (motor_rpm > (float)UINT16_MAX) {
        motor_rpm = (float)UINT16_MAX;
    }

    float angle_deg = omg2deg(v_c_mps * 1000.0f, omega_c);
    if (!isfinite(angle_deg)) {
        Controller_Reset();
        return control_signal;
    }
    if (angle_deg < -servo_angle_limit_deg) {
        angle_deg = -servo_angle_limit_deg;
    } else if (angle_deg > servo_angle_limit_deg) {
        angle_deg = servo_angle_limit_deg;
    }

    control_signal.v_c_rpm = (uint16_t)(motor_rpm + 0.5f);
    // The SPI command uses tenths of a degree, with symmetric rounding.
    control_signal.angle_c_ddegrees = (int16_t)lroundf(angle_deg * 10.0f);
    return control_signal;
}

void Controller_SetDVelocity(float desired_velocity){
    VelocityRamp_SetTarget(desired_velocity);
}

void Controller_Reset(void){
    VelocityRamp_Reset();
    control_signal.angle_c_ddegrees = 0;
    control_signal.v_c_rpm = 0;
}
static float R2steering(float R)
{
    float abs_R = fabsf(R);

    // Saturate tight turns before evaluating the reciprocal-radius polynomial.
    if (abs_R < minimum_turning_radius_mm) {
        abs_R = minimum_turning_radius_mm;
    }

    float u = 1000.0f / abs_R;

    float angle = -0.8004825953f;
    angle = angle * u + 13.7002253494f;
    angle = angle * u - 0.1875228307f;

    // Preserve steering direction
    return -copysignf(angle, R);
}
static float steering2degrees(float angle_steering)
{
    if (angle_steering < -steering_calibration_limit_deg) {
        angle_steering = -steering_calibration_limit_deg;
    } else if (angle_steering > steering_calibration_limit_deg) {
        angle_steering = steering_calibration_limit_deg;
    }

    float z = (angle_steering - -0.4202406695f) / 29.4178734135f;
    float angle = -0.1858109524f;
    angle = angle * z + 0.3838690215f;
    angle = angle * z + -14.7244084071f;
    angle = angle * z + 0.3296976482f;
    return angle;
}
static float R2degrees(float R){
    float angle_steering = R2steering(R);
    float angle = steering2degrees(angle_steering);
    return angle;
}
static float omg2deg(float velocity_mmps, float omega){
    if (velocity_mmps <= 0.0f || fabsf(omega) < 1e-6f) {
        return 0.0f;
    }

    float R = velocity_mmps / omega;
    float angle = R2degrees(R);

    return angle;
}

