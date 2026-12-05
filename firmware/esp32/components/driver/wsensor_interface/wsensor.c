#include "wsensor.h"
#include "board.h"
#include "esp_adc/adc_oneshot.h"

#include <stddef.h>

static adc_oneshot_unit_handle_t ws_adc_handle;
static adc_channel_t ws_adc_channel;

esp_err_t WS_Init(void){
    if (ws_adc_handle != NULL) {
        return ESP_OK;
    }

    adc_unit_t unit;
    adc_channel_t channel;
    esp_err_t err = adc_oneshot_io_to_channel(WS_PIN, &unit, &channel);
    if (err != ESP_OK) {
        return err;
    }

    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    adc_oneshot_unit_handle_t handle = NULL;
    err = adc_oneshot_new_unit(&unit_config, &handle);
    if (err != ESP_OK) {
        return err;
    }

    const adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12
    };
    err = adc_oneshot_config_channel(handle, channel, &channel_config);
    if (err != ESP_OK) {
        adc_oneshot_del_unit(handle);
        return err;
    }

    ws_adc_channel = channel;
    ws_adc_handle = handle;
    return ESP_OK;
}

esp_err_t WS_GetADC(uint16_t *adc_raw){
    if (adc_raw == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (ws_adc_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    int raw;
    esp_err_t err = adc_oneshot_read(ws_adc_handle, ws_adc_channel, &raw);
    if (err != ESP_OK) {
        return err;
    }

    *adc_raw = (uint16_t)raw;
    return ESP_OK;
}
