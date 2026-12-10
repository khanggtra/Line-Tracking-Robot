#ifndef SPI_INTERFACE_H
#define SPI_INTERFACE_H

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#define SPI_FRAME_SIZE 5U   // 16-bit speed, 16-bit displacement, 8-bit button


void SPIInterface_Init(void); // Initialize the SPI interface
void SPIInterface_Process(void); // Process transmitted and received data over SPI
// Consume a newly completed frame once; false means no new frame is available.
bool SPIInterface_getRXdata(uint8_t *RX_data);
void SPIInterface_setTXdata(uint8_t *TX_data);

#endif /* SPI_INTERFACE_H */
