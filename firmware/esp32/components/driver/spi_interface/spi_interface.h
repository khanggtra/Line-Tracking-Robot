#ifndef SPI_INTERFACE_H
#define SPI_INTERFACE_H

#include <stdint.h>
#include "esp_err.h"
#define SPI_FRAME_SIZE 5

esp_err_t SPI_Init(void);
// Exchange a complete frame synchronously using the caller's buffers.
esp_err_t SPI_Transfer(const uint8_t *tx, uint8_t *rx);

#endif /*SPI_INTERFACE*/
