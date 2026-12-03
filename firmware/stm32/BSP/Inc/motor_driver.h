#ifndef MOTTOR_DRIVER_H
#define MOTTOR_DRIVER_H

#define MD_PWM_MAX 1000
#define MD_PWM_MIN -1000

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "main.h"

void MD_init(void); // Initialize the motor driver
void MD_setduty(int32_t duty); // Set the duty cycle of the motor driver, where duty is a value between -1000 and 1000
void MD_Brake(void); // Apply the brake to the motor



#endif /* MOTTOR_DRIVER_H */