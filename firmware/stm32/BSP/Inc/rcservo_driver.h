#ifndef RECSERVO_DRIVER_H
#define RECSERVO_DRIVER_H

#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "main.h"

#define RS_MIN_PULSE_WIDTH_US 544
#define RS_MAX_PULSE_WIDTH_US 2400
#define RS_REFRESH_INTERVAL 20000

#define RS_ANGLE_MIN (-900)
#define RS_ANGLE_MAX 900
#define RC_ANGLE_DEFAULT 0

#define RS_ANGLE_MIN_LIMIT -400
#define RS_ANGLE_MAX_LIMIT 400

void RS_init(void); // Initialize the RC servo driver
void RS_setangle(int32_t angle); // Set the angle of the RC servo driver,

#endif /* RECSERVO_DRIVER_H */