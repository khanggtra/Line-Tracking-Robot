#include "controller.h"
#include "sampling_manager.h"
#include "output_manager.h"
#include <stdint.h>


#define DCMOTOR_OUTPUT_MAX 100.0f
#define DCMOTOR_OUTPUT_MIN (-100.0f)
#define DCMOTOR_OUTPUT_MAX_STEP 50.0f

#define DCMOTOR_DUTY_SCALE 10.0f

//Tunning
volatile float monitor_reference_speed_rpm = 0.0f;
volatile float monitor_actual_speed_rpm = 0.0f;
volatile float monitor_error_rpm = 0.0f;
volatile float monitor_pi_output = 0.0f;
volatile int32_t monitor_pwm = 0;

Control_t control_signal;

volatile float Kp = DCMOTOR_KP_DISCRETE;
volatile float Ki = DCMOTOR_KI_DISCRETE;
void Controller_Init(void){
    control_signal.e_k_1 = 0.0f;
    control_signal.u_k_1 = 0.0f;

    control_signal.duty_cycle = 0; //range: -1000 to 1000, where negative values indicate reverse direction
    control_signal.angle = 0;
}

static void Motor_controller(SamplingManager_t sample);
static void RCservo_controller(SamplingManager_t sample);

//Get the speed reference from sampling module and the feedbacked speed from Speed estimator module.
//Calculate the duty cycle output.
//Update the duty cycle in output manager.
void Controller_update(void){
    static SamplingManager_t sample;
    Sampling_getSample(&sample);
    Motor_controller(sample);
    RCservo_controller(sample);

    monitor_reference_speed_rpm = sample.reference_speed_rpm;
    monitor_actual_speed_rpm = sample.speed_rpm;
    monitor_error_rpm = control_signal.e_k_1;
    monitor_pi_output = control_signal.u_k_1;
    monitor_pwm = control_signal.duty_cycle;

    Output_setRCservoangle(control_signal.angle);
    Output_setDCmotorduty(control_signal.duty_cycle);
}

static void Motor_controller(SamplingManager_t sample){
    float error;
    float delta_u;
    float u_new;

    // Calculate speed error
    error = sample.reference_speed_rpm - sample.speed_rpm;

    // Calculate incremental PI output
    delta_u = Kp * (error - control_signal.e_k_1) + Ki * error;

    // Limit the output change to 20 percentage points per update.
    if (delta_u > DCMOTOR_OUTPUT_MAX_STEP)
    {
        delta_u = DCMOTOR_OUTPUT_MAX_STEP;
    }
    else if (delta_u < -DCMOTOR_OUTPUT_MAX_STEP)
    {
        delta_u = -DCMOTOR_OUTPUT_MAX_STEP;
    }

    // Update previous error
    control_signal.e_k_1 = error;

    // Calculate new controller output
    u_new = control_signal.u_k_1 + delta_u;

    // Apply output saturation
    if (u_new > DCMOTOR_OUTPUT_MAX)
    {
        u_new = DCMOTOR_OUTPUT_MAX;
    }
    else if (u_new < DCMOTOR_OUTPUT_MIN)
    {
        u_new = DCMOTOR_OUTPUT_MIN;
    }

    // Update controller state
    control_signal.u_k_1 = u_new;

    // Convert controller output to PWM command
    control_signal.duty_cycle = (int32_t)(DCMOTOR_DUTY_SCALE * u_new);
}

static void RCservo_controller(SamplingManager_t sample){
    control_signal.angle = sample.reference_steering_angle_ddegrees;
}
