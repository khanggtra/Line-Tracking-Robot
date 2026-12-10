#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>
#include <stdbool.h>

#define CONTROLLER_DEFAULT_K2 75.0f
#define CONTROLLER_DEFAULT_K3 5.0f

typedef struct {
    float k2;
    float k3;
} ControllerGains_t;

typedef struct{
    uint16_t v_c_rpm;
    int16_t angle_c_ddegrees; // Servo reference in tenths of a degree.
} Control_t;

void Controller_Init(void);
// Temporary runtime tuning; reset/stop preserves gains, initialization restores defaults.
bool Controller_SetGains(float k2, float k3);
ControllerGains_t Controller_GetGains(void);
// Calculate references without changing robot state or transmitting output.
Control_t Controller_update(float lateral_error_mm, float heading_error_rad);
// Set target in m/s: ramp up/down at the limits in velocity_ramp.h.
void Controller_SetDVelocity(float desired_velocity);
// Clear output and reset the ramp and target to zero.
void Controller_Reset(void);

#endif /*CONTROLLER_H*/
