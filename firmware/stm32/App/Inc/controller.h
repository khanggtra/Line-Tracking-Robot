#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdint.h>

//Controller of DC motor
#define DCMOTOR_KP_DISCRETE 0.20f
#define DCMOTOR_KI_DISCRETE 0.113f

typedef struct{
    float e_k_1;
    float u_k_1;
    uint32_t angle;
    int32_t duty_cycle;
} Control_t;

void Controller_Init(void);
void Controller_update(void);
void Controller_getControlSinal(Control_t *control);

#endif /*CONTROLLER_H*/