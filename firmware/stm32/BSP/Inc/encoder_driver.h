#ifndef ENCODER_DRIVER_H
#define ENCODER_DRIVER_H

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "timebase_driver.h"
#include "main.h"

typedef struct {
    uint16_t count; // Current 16-bit encoder counter value
    uint32_t time_us; // Time of the last encoder count update in microseconds
} Encoder_t;

void Encoder_Init(void); // Initialize the encoder driver
void Encoder_GetCount(Encoder_t* encoder); // Get the current encoder count

#endif /* ENCODER_DRIVER_H */