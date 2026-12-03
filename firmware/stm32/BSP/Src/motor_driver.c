#include "motor_driver.h"
#include "stm32f1xx_hal.h"

extern TIM_HandleTypeDef htim1; // Declare the timer handle for TIM1
static uint32_t arr;

void MD_init(void)
{
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }

    // Get the auto-reload register value for the timer to calculate the duty cycle
    arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
}

void MD_setduty(int32_t duty)
{
    if (duty > MD_PWM_MAX)
        duty = MD_PWM_MAX;
    else if (duty < MD_PWM_MIN)
        duty = MD_PWM_MIN;
    //Calculate the compare value based on the duty cycle and the auto-reload register value
    uint32_t ccr_value;
    int32_t magnitude = duty >= 0 ? duty : -duty;
    ccr_value = ((uint32_t)magnitude * (arr + 1U)) / (uint32_t)MD_PWM_MAX;
    if (duty >= 0)
    {
        //The motor is running in the forward direction, set the compare value for channel 1 and set channel 2 to 0
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_value);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    }
    else
    {
        //The motor is running in the reverse direction, set the compare value for channel 2 and set channel 1 to 0
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_value);
    }
}

void MD_Brake(void)
{
    //Set both channels to 0 to apply the brake
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
}