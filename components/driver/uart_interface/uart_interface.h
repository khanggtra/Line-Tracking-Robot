#ifndef UART_INTERFACE_H
#define UART_INTERFACE_H
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"


#define UART_RX_BUFFER_SIZE 512
#define UART_TX_BUFFER_SIZE 512 

esp_err_t UART_Init(void);
int UART_Transmit(const uint8_t* data, size_t length);
int UART_Receive(uint8_t* data, size_t length, uint32_t timeout_ms);
esp_err_t UART_GetAvailableData(size_t *available_bytes);

#endif /*UART_INTERFACE_H*/