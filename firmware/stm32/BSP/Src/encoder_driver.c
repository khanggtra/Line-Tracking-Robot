#include "encoder_driver.h"

extern TIM_HandleTypeDef htim4; // Declare the timer handle for TIM4

void Encoder_Init(void) {
    //Reset the encoder count to zero
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    // Initialization code for the encoder driver
    if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) {
        Error_Handler();
    }
}

void Encoder_GetCount(Encoder_t *encoder) {
    // Read the current encoder count from the timer's counter register
    encoder->count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    encoder->time_us = (uint32_t)(100 * Timebase_GetTickCount()); // Update the time to the current tick count in microseconds
}
