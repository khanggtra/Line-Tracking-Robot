#ifndef SAMPLING_MANAGER_H
#define SAMPLING_MANAGER_H

#include "line_tracking.h"
#include "slaveunit_interface.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    LineObservation_t line;
    FeedbackData_t feedback;
    int8_t camera_lamp_on;
    int32_t wsensor_adc; // Raw ADC (0..4095); -1 if the latest read failed.
    int64_t camera_sample_time_us; // Last successfully converted vector, not last polling attempt.
} SamplingManager_t;

void Sampling_Init(void); // Initialize the sampling manager
// The caller selects camera features; sampling does not depend on mission state.
void Sampling_updateSample(bool track_intersections);
void Sampling_getSample(SamplingManager_t *sample_out); //Get sample to calculate control signal

#endif // SAMPLING_MANAGER_H
