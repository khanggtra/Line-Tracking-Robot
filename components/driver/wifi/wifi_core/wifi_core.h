
#ifndef WIFI_CORE_H
#define WIFI_CORE_H
#include <stdbool.h>

#include "esp_err.h"

/* Initialize Wi-Fi Access Point */
esp_err_t WIFI_CoreInit(void);

/* Get Wi-Fi initialization status */
bool WIFI_CoreIsInitialized(void);

#endif /* WIFI_CORE_H */
