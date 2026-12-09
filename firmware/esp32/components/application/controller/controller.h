#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>

typedef struct{
    uint16_t v_c_rpm;
    int16_t angle_c_ddegrees; // Servo reference in tenths of a degree.
} Control_t;

void Controller_Init(void);
// Calculate references without changing robot state or transmitting output.
Control_t Controller_update(float lateral_error_mm, float heading_error_rad);
// Set target in m/s: ramp up at 1.25 m/s^2; lower targets apply immediately.
void Controller_SetDVelocity(float desired_velocity);
// Clear output and reset the ramp and target to zero.
void Controller_Reset(void);

#endif /*CONTROLLER_H*/
