#include "sampling_manager.h"
#include "wsensor.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include <stddef.h>

static SamplingManager_t sample = {.wsensor_adc = -1, .camera_lamp_on = -1};
static portMUX_TYPE sample_mux = portMUX_INITIALIZER_UNLOCKED;

void Sampling_Init(void)
{
    Line_Init();
    (void)WS_Init();
}

void Sampling_updateSample(bool track_intersections)
{
    SamplingManager_t next = {0};
    Line_Update(track_intersections);
    Line_GetObservation(&next.line);
    next.camera_sample_time_us = esp_timer_get_time();
    Slave_getFeedback(&next.feedback);
    next.camera_lamp_on = Camera_GetLampState();

    uint16_t adc_raw;
    next.wsensor_adc = WS_GetADC(&adc_raw) == ESP_OK ? (int32_t)adc_raw : -1;

    portENTER_CRITICAL(&sample_mux);
    sample = next;
    portEXIT_CRITICAL(&sample_mux);
}

void Sampling_getSample(SamplingManager_t *sample_out)
{
    if (sample_out == NULL) {
        return;
    }
    portENTER_CRITICAL(&sample_mux);
    *sample_out = sample;
    portEXIT_CRITICAL(&sample_mux);
}
