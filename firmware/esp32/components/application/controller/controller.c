#include "controller.h"
#include "robot_model.h"
#include "velocity_ramp.h"
#include "freertos/FreeRTOS.h"

#include <math.h>

static Control_t control_signal;

// Gains use lateral error in meters and heading error in radians.
static ControllerGains_t controller_gains = {
    .k2 = CONTROLLER_DEFAULT_K2, .k3 = CONTROLLER_DEFAULT_K3
};
static portMUX_TYPE gains_mux = portMUX_INITIALIZER_UNLOCKED;

static const float desired_omega_radps = 0.0f;

// DA2.xlsx measures radii down to 197.25895 mm; round up into that range.
#define MINIMUM_TURNING_RADIUS_MM 200.0f
// appro2.m fits the steering-to-servo model over [-30, 30] degrees.
#define STEERING_LIMIT_DEG 60.0f
// Match the mechanical limits enforced by STM32's rcservo_driver.h.
#define SERVO_ANGLE_LIMIT_DEG 40.0f

void Controller_Init(void){
    (void)Controller_SetGains(CONTROLLER_DEFAULT_K2, CONTROLLER_DEFAULT_K3);
    Controller_Reset();
}

bool Controller_SetGains(float k2, float k3)
{
    if (!isfinite(k2) || !isfinite(k3) || k2 < 0.0f || k3 < 0.0f) return false;
    portENTER_CRITICAL(&gains_mux);
    controller_gains = (ControllerGains_t){.k2 = k2, .k3 = k3};
    portEXIT_CRITICAL(&gains_mux);
    return true;
}

ControllerGains_t Controller_GetGains(void)
{
    portENTER_CRITICAL(&gains_mux);
    const ControllerGains_t gains = controller_gains;
    portEXIT_CRITICAL(&gains_mux);
    return gains;
}
static float omg2deg(float velocity_mmps, float omega);

Control_t Controller_update(float lateral_error_mm, float heading_error_rad){
    if (!isfinite(lateral_error_mm) || !isfinite(heading_error_rad)) {
        Controller_Reset();
        return control_signal;
    }
    const float desired_velocity_mps = VelocityRamp_GetVelocity();
    const ControllerGains_t gains = Controller_GetGains();
    // Sampling publishes lateral error in mm; the controller uses SI units.
    const float lateral_error_m = lateral_error_mm / 1000.0f;
    float v_c_mps = desired_velocity_mps * cosf(heading_error_rad);
    float omega_c = desired_omega_radps
                  + gains.k2 * desired_velocity_mps * lateral_error_m
                  + gains.k3 * sinf(heading_error_rad);
    float motor_rpm = Robot_MpsToMotorRpm(v_c_mps);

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
    if (angle_deg < -SERVO_ANGLE_LIMIT_DEG) {
        angle_deg = -SERVO_ANGLE_LIMIT_DEG;
    } else if (angle_deg > SERVO_ANGLE_LIMIT_DEG) {
        angle_deg = SERVO_ANGLE_LIMIT_DEG;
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
    if (abs_R < MINIMUM_TURNING_RADIUS_MM) {
        abs_R = MINIMUM_TURNING_RADIUS_MM;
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
    if (angle_steering < -STEERING_LIMIT_DEG) {
        angle_steering = -STEERING_LIMIT_DEG;
    } else if (angle_steering > STEERING_LIMIT_DEG) {
        angle_steering = STEERING_LIMIT_DEG;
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

