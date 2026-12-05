#ifndef WSENSOR_H
#define WSENSOR_H
#include <stdint.h>
#include "esp_err.h"

// Initialize the ADC channel mapped to WS_PIN. Call once before reading.
esp_err_t WS_Init(void);

// Read a 12-bit raw ADC value (0..4095), not a calibrated weight.
// Call from task context; adc_raw is unchanged if the read fails.
esp_err_t WS_GetADC(uint16_t *adc_raw);

#endif /*WSENSOR_H*/
