#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>

#define LYAPUNOV_CONTROLLER_K2 200.0f
#define LYAPUNOV_CONTROLLER_K3 0.1f

typedef struct{
    uint16_t v_c_rpm;
    int16_t angle_c_ddegrees;
} Control_t;

void Controller_Init(void);
// Calculate references without changing robot state or transmitting output.
Control_t Controller_update(void);
void Controller_Reset(void);

#endif /*CONTROLLER_H*/
