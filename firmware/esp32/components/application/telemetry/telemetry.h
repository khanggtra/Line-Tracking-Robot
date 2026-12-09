#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "esp_err.h"

// Publish the latest sensor snapshot and robot state to the Wi-Fi service.
esp_err_t Telemetry_Update(void);

#endif /* TELEMETRY_H */
