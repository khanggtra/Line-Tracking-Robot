#include "rcservo_driver.h"
#include <stdint.h>

extern TIM_HandleTypeDef htim2; // Declare the timer handle for TIM2
static uint32_t arr;

void RS_init(void) {
    // Initialization code for the RC servo driver
    arr = __HAL_TIM_GET_AUTORELOAD(&htim2);
    RS_setangle(RC_ANGLE_DEFAULT);

    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK) {
        Error_Handler();
    }

}

void RS_setangle(int32_t angle) {
    if (angle < RS_ANGLE_MIN_LIMIT)
        angle = RS_ANGLE_MIN_LIMIT;
    else if (angle > RS_ANGLE_MAX_LIMIT)
        angle = RS_ANGLE_MAX_LIMIT;

    uint32_t pulse_width_us = RS_MIN_PULSE_WIDTH_US
    + ((uint32_t)(angle - RS_ANGLE_MIN)
       * (RS_MAX_PULSE_WIDTH_US - RS_MIN_PULSE_WIDTH_US))
      / (RS_ANGLE_MAX - RS_ANGLE_MIN);
      
    uint32_t ccr_value = (pulse_width_us * (arr + 1U)) / RS_REFRESH_INTERVAL;
    // Set the compare value for channel 3 to control the servo position
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, ccr_value);
}