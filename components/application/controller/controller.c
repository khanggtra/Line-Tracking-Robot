#include "controller.h"
#include "sampling_manager.h"
#include "line_tracking.h"
#include "output.h"
#include "robot.h"

#include <math.h>

Control_t control_signal;

static const float desired_velocity_mps = 0.6f;
static const float desired_omega_radps = 0.0f;

void Controller_Init(void){
    return;
}
static float omg2deg(float velocity_mmps, float omega);

void Controller_update(void){
    SamplingManager_t sample;
    Sampling_getSample(&sample);
    
    if(Line_isEndLine()){
        control_signal.v_c_rpm = 0;
        control_signal.angle_c_ddegrees = 900;
        Robot_SetState(ROBOT_DONE);
    }
    else{
        float v_c_mps = desired_velocity_mps * cosf(sample.e3);
        float omega_c = desired_omega_radps
                      + LYAPUNOV_CONTROLLER_K2 * desired_velocity_mps * sample.e2
                      + LYAPUNOV_CONTROLLER_K3 * sinf(sample.e3);
        float wheel_diameter_m = WHEEL_DIAMETER / 1000.0f;
        float motor_rpm = v_c_mps * 60.0f * MOTOR2WHEEL_RATIO /
                          (M_PI * wheel_diameter_m);

        control_signal.v_c_rpm = (uint16_t)(motor_rpm + 0.5f);
        control_signal.angle_c_ddegrees =
            (int16_t)omg2deg(v_c_mps * 1000.0f, omega_c);
    }
    Output_setSpeed(control_signal.v_c_rpm);
    Output_setAngle(control_signal.angle_c_ddegrees);
}
static float R2steering(float R)
{
    if (fabsf(R) > 2000.0f) {
        return 0.0f;
    }

    float z = (fabsf(R) - 1298.9877200000f) / 1009.2928400000f;

    float angle_steering = -6.8038758639f;
    angle_steering = angle_steering * z + 8.3064809152f;
    angle_steering = angle_steering * z - 1.8336961968f;
    angle_steering = angle_steering * z + 3.8413694944f;
    angle_steering = angle_steering * z - 8.1134449802f;
    angle_steering = angle_steering * z + 10.4552107482f;

    return copysignf(fabsf(angle_steering), R);
}
static float steering2degrees(float displacement)
{
    if (displacement == 0.0f) {
        return 0.0f;
    }

    // Convert displacement to steering angle in radians
    float angle_steering_rad = fabsf(displacement) / 12.0f;

    // Convert steering angle from radians to degrees
    float angle_steering_deg = angle_steering_rad * 180.0f / M_PI;

    // Normalize input
    float z = (angle_steering_deg - 0.7184860526f) / 8.1297100000f;

    // Evaluate the cubic polynomial using Horner's method
    float degree = 0.4345103684f;
    degree = degree * z - 0.5476300752f;
    degree = degree * z + 19.3052150791f;
    degree = degree * z + 1.5928044594f;

    return copysignf(fabsf(degree), displacement);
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

