#include "timebase_driver.h"

extern TIM_HandleTypeDef htim3; // Declare the timer handle for TIM3
static volatile uint32_t tick_count = 0;

void Timebase_Init(void)
{
    // Initialize the timer (TIM3) for the timebase
        if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
    {
        Error_Handler();
    }
}

uint32_t Timebase_GetTickCount(void)
{
    // Return the current tick count
    return tick_count;
}

void Timebase_OnTickISR(void)
{
    // Update the tick count every time the timer interrupt occurs
    tick_count++;
}
