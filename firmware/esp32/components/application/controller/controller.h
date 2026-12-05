#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>

// Gains use lateral error in meters and heading error in radians.
#define LYAPUNOV_CONTROLLER_K2 400.0f
#define LYAPUNOV_CONTROLLER_K3 30.0f

typedef struct{
    uint16_t v_c_rpm;
    int16_t angle_c_ddegrees; // Servo reference in tenths of a degree.
} Control_t;

void Controller_Init(void);
// Calculate references without changing robot state or transmitting output.
Control_t Controller_update(void);
void Controller_Reset(void);

#endif /*CONTROLLER_H*/
