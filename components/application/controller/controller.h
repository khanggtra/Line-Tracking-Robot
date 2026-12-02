#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>

#define LYAPUNOV_CONTROLLER_K2 1.0f
#define LYAPUNOV_CONTROLLER_K3 1.0f

typedef struct{
    uint16_t v_c_rpm;
    int16_t angle_c_ddegrees;
} Control_t;

void Controller_Init(void);
void Controller_update(void);

#endif /*CONTROLLER_H*/