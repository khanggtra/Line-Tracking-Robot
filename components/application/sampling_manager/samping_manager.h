#ifndef SAMPLING_MANAGER_H
#define SAMPLING_MANAGER_H

#define MODEL_E_DISTANCE 1.0f
#define MODEL_L_DISTANCE 1.0f

#define RATIO 4.07f // Ratio of the motor count to the wheel

#define PPR_EFFECTIVE 193.6f // Pulses per revolution of the encoder 
// PPR_EFFECTIVE = PPR(11) * RATIO(4.4) * ENCODER_MODE(4) = 11 * 4.4 * 4 = 193.6

#define WHEEL_DIAMETER 65.0f //(mm) Diameter of the wheel

#include "wifi_interface.h"

typedef struct {
    float e2;
    float e3;
    float velocity_d;
    float omega_d;

    float current_angle;
} SamplingManager_t;

void Sampling_Init(void); // Initialize the sampling manager
void Sampling_updateSample(void); //Sampling
void Sampling_getSample(SamplingManager_t *sample_out); //Get sample to calculate control signal
esp_err_t Sampling_sendStatus(void); //Send the status of robot via wifi

#endif // SAMPLING_MANAGER_H