#include "speed_estimator.h"
#include "scheduler.h"
#include "encoder_driver.h"

#define MM_PER_ENCODER_COUNT \
    (3.14f * WHEEL_DIAMETER / (PPR_EFFECTIVE * RATIO))
#define RPM_PER_ENCODER_COUNT_DELTA \
    (60.0f * 1000000.0f / (PPR_EFFECTIVE * SCHEDULER_VELOCITY_SAMPLING_INTERVAL_US))

static SpeedEstimator_t speed_estimator; // Global variable to store the speed estimator data
static uint16_t previous_encoder_count;

void SpeedEstimator_Init(void) {
    Encoder_Init();
    previous_encoder_count = 0U;
    speed_estimator.speed_rpm = 0;
    speed_estimator.displacement_mm = 0U;
    speed_estimator.time_us = 0U;
}

void SpeedEstimator_updateSpeednDisplacement(void) {
    Encoder_t current_encoder;
    Encoder_GetCount(&current_encoder);

    uint16_t wrapped_delta =
        (uint16_t)(current_encoder.count - previous_encoder_count);
    int32_t delta_count = wrapped_delta;
    // Interpret the modular counter difference as a signed delta.
    if (wrapped_delta > INT16_MAX) {
        delta_count -= (int32_t)UINT16_MAX + 1;
    }
    delta_count *= ENCODER_DIRECTION;
    previous_encoder_count = current_encoder.count;

    speed_estimator.displacement_mm =
        (uint16_t)((float)current_encoder.count * MM_PER_ENCODER_COUNT);

    float speed_rpm = (float)delta_count * RPM_PER_ENCODER_COUNT_DELTA;
    if (speed_rpm > (float)INT16_MAX) {
        speed_rpm = (float)INT16_MAX;
    } else if (speed_rpm < (float)INT16_MIN) {
        speed_rpm = (float)INT16_MIN;
    }
    speed_estimator.speed_rpm = (int16_t)speed_rpm;
}

void SpeedEstimator_getSpeed(int16_t *speed) {
    *speed = speed_estimator.speed_rpm;
}

void SpeedEstimator_getDisplacement(uint16_t *displacement){
    *displacement = speed_estimator.displacement_mm;
}