#ifndef SAMPLING_MANAGER_H
#define SAMPLING_MANAGER_H

#define MODEL_E_DISTANCE 1.0f
#define MODEL_L_DISTANCE 1.0f

#define RATIO 4.4f // Ratio of the motor count to the wheel
#define PPR 11.0f // Pulses per revolution of the encoder
#define ENCODER_MODE 4.0f // Encoder mode (4 for quadrature encoder)
#define GEAR_RATIO (44.0f/27.0f)
#define DIFFERENTIAL 2.5f //Ratio of the differential

#define MOTOR2WHEEL_RATIO GEAR_RATIO*DIFFERENTIAL

#define PPR_EFFECTIVE (PPR * RATIO * ENCODER_MODE) // Pulses per revolution of the encoder 
// PPR_EFFECTIVE = PPR(11) * RATIO(4.4) * ENCODER_MODE(4) = 11 * 4.4 * 4 = 193.6

#define WHEEL_DIAMETER 65.0f //(mm) Diameter of the wheel

#include "wifi_interface.h"

typedef struct {
    float e2;
    float e3;
    float velocity; // Measured vehicle velocity in m/s.
    int32_t wsensor_adc; // Raw ADC (0..4095); -1 if the latest read failed.
    bool line_detected;
    WIFI_LineVector_t line_vector;
    int64_t camera_sample_time_us;
} SamplingManager_t;

void Sampling_Init(void); // Initialize the sampling manager
void Sampling_updateSample(void); //Sampling
void Sampling_getSample(SamplingManager_t *sample_out); //Get sample to calculate control signal
esp_err_t Sampling_sendStatus(void); //Send the status of robot via wifi

#endif // SAMPLING_MANAGER_H
