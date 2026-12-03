#ifndef TIMEBASE_DRIVER_H
#define TIMEBASE_DRIVER_H

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "main.h"

void Timebase_Init(void); // Initialize the timebase timer (TIM3)

uint32_t Timebase_GetTickCount(void); // Get the current tick count

void Timebase_OnTickISR(void); //Update the tick count every time the timer interrupt occurs 

#endif /* TIMEBASE_DRIVER_H */