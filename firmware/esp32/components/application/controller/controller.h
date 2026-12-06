#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>

// Gains use lateral error in meters and heading error in radians.
#define LYAPUNOV_CONTROLLER_K2 135.0f
#define LYAPUNOV_CONTROLLER_K3 10.0f

#define VELOCITY_DEFAULT 0.8f
#define VELOCITY_AFTER_LOAD 0.5f
#define VELOCITY_AFTER_INTERSECTION 0.8f
#define VELOCITY_LOW 0.45f

typedef struct{
    uint16_t v_c_rpm;
    int16_t angle_c_ddegrees; // Servo reference in tenths of a degree.
} Control_t;

void Controller_Init(void);
// Calculate references without changing robot state or transmitting output.
Control_t Controller_update(void);
// Set target in m/s: ramp up at 1.25 m/s^2; lower targets apply immediately.
void Controller_SetDVelocity(float desired_velocity);
// Clear output and reset the ramp and target to zero.
void Controller_Reset(void);

#endif /*CONTROLLER_H*/
