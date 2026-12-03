#ifndef SAMPLING_MANAGER_H
#define SAMPLING_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include "speed_estimator.h"
#include "masterunit_interface.h"
#include "main.h"

typedef struct {
    int16_t speed_rpm; // Actual speed in rpm
    int16_t reference_speed_rpm; // Reference velocity in mm/s
    int16_t reference_steering_angle_ddegrees; // Reference steering angle in degrees
} SamplingManager_t;

void Sampling_Init(void); // Initialize the sampling manager
void Sampling_getSample(SamplingManager_t *sample_out); //Get sample to calculate control sinal
void Sampling_sendStatus(void); //Send the displacement value to Master unit module

#endif // SAMPLING_MANAGER_H