#include "uart_interface.h"
#include "board.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"

esp_err_t UART_Init(void){
    if (uart_is_driver_installed(UART_PORT)) return ESP_OK;
    uart_config_t uart_config = {
        .baud_rate = UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    esp_err_t err = uart_param_config(
        UART_PORT,
        &uart_config
    );
    if (err != ESP_OK) {
        return err;
    }

    err = uart_set_pin(
        UART_PORT,
        PIN_UART_TX,
        PIN_UART_RX,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );
    if (err != ESP_OK) {
        return err;
    }

    return uart_driver_install(
        UART_PORT,              //uart num
        UART_RX_BUFFER_SIZE,    
        UART_TX_BUFFER_SIZE,
        0,                      //queue size
        NULL,                   //uart queue
        0                       //int_alloc_flags
    );
}
//Update the TX date and ready to transmit
int UART_Transmit(const uint8_t* data, size_t length){
    if (data == NULL || length == 0U) {
        return -1;
    }

    return uart_write_bytes(
        UART_PORT,
        data,
        length
    );
}

//Wait to get data and write data to buffer
int UART_Receive(uint8_t* data, size_t length, uint32_t timeout_ms){
    if (length == 0) return 0;
    if (data == NULL) return -1;
    // Round up to ticks; a zero timeout remains non-blocking.
    TickType_t timeout_ticks = (TickType_t)(
        ((uint64_t)timeout_ms * configTICK_RATE_HZ + 999U) / 1000U //round up
    );
    // Block for one byte only. ESP-IDF may reuse the full timeout for each
    // ring-buffer fragment when asked to fill a larger buffer. Return available
    // bytes so the packet reader can recheck its absolute deadline each time.
    int received = uart_read_bytes(UART_PORT, data, 1, timeout_ticks);
    if (received <= 0 || length == 1) return received;
    const int available = uart_read_bytes(UART_PORT, data + 1, length - 1, 0);
    return available < 0 ? -1 : received + available;
}
//Check num of available space in RX buffer
esp_err_t UART_GetAvailableData(size_t *available_bytes){
    if (available_bytes == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    return uart_get_buffered_data_len(
        UART_PORT,
        available_bytes
    );
}
