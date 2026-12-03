
#ifndef WIFI_OTA_H
#define WIFI_OTA_H

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    WIFI_OTA_STATE_IDLE = 0,
    WIFI_OTA_STATE_RECEIVING,
    WIFI_OTA_STATE_VALIDATING,
    WIFI_OTA_STATE_SUCCESS,
    WIFI_OTA_STATE_FAILED
} wifi_ota_state_t;

/**
 * @brief Initialize HTTP OTA server.
 *
 * Call after Wi-Fi SoftAP initialization.
 */
esp_err_t WIFI_OTA_Init(void);

/**
 * @brief Stop HTTP OTA server.
 */
esp_err_t WIFI_OTA_Deinit(void);

/**
 * @brief Check whether OTA is in progress.
 */
bool WIFI_OTA_IsInProgress(void);

/**
 * @brief Get current OTA state.
 */
wifi_ota_state_t WIFI_OTA_GetState(void);

#ifdef __cplusplus
}
#endif

#endif
