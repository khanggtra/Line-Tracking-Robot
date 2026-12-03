#ifndef SPEED_ESTIMATOR_H
#define SPEED_ESTIMATOR_H

#include <stdint.h>

#define ENCODER_DIRECTION    -1

#define RATIO 4.07f // Ratio of the encoder count to the speed

#define PPR_EFFECTIVE 193.6f // Pulses per revolution of the encoder 
// PPR_EFFECTIVE = PPR(11) * RATIO(4.4) * ENCODER_MODE(4) = 11 * 4.4 * 4 = 193.6

#define WHEEL_DIAMETER 65.0f //(mm) Diameter of the wheel

typedef struct {
    int16_t speed_rpm; // Current signed speed in rpm
    uint16_t displacement_mm; // Current displacement in mm
    uint32_t time_us; // Time of the last speed update in microseconds
} SpeedEstimator_t;


void SpeedEstimator_Init(void); // Initialize the speed estimator

void SpeedEstimator_updateSpeednDisplacement(void); // Update the speed based on the encoder count

void SpeedEstimator_getSpeed(int16_t *speed); // Get the current speed in rpm
void SpeedEstimator_getDisplacement(uint16_t *displacement); // Get the current displacement in mm
#endif /* SPEED_ESTIMATOR_H */