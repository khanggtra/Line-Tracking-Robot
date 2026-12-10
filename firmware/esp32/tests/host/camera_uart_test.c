#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "camera_interface.h"
#include "driver/uart.h"
#include "freertos/task.h"

static int64_t now_us = 1000000;
static int64_t fragment_interval_us;
static int64_t next_byte_us;
static uint8_t response[32];
static size_t response_size, response_offset;
static bool installed;
static unsigned int install_calls;

int64_t esp_timer_get_time(void) { return now_us; }
void vTaskDelay(TickType_t ticks) { now_us += ticks * 1000LL; }
bool uart_is_driver_installed(uart_port_t port) { (void)port; return installed; }
esp_err_t uart_param_config(uart_port_t port, const uart_config_t *config)
{
    (void)port; assert(config->baud_rate == 115200); return ESP_OK;
}
esp_err_t uart_set_pin(uart_port_t port, int tx, int rx, int rts, int cts)
{
    (void)port; (void)tx; (void)rx; (void)rts; (void)cts; return ESP_OK;
}
esp_err_t uart_driver_install(uart_port_t port, int rx, int tx, int size, void *queue, int flags)
{
    (void)port; (void)rx; (void)tx; (void)size; (void)queue; (void)flags;
    install_calls++; installed = true; return ESP_OK;
}
esp_err_t uart_get_buffered_data_len(uart_port_t port, size_t *size)
{
    (void)port; *size = 0; return ESP_OK;
}

int uart_write_bytes(uart_port_t port, const void *buffer, size_t length)
{
    (void)port;
    const uint8_t *request = buffer;
    memset(response, 0, sizeof(response));
    response_offset = 0;
    response[0] = 0xAF; response[1] = 0xC1;
    if (request[2] == 0x30) {
        const uint8_t vector[] = {1, 6, 39, 50, 39, 0, 7, 4};
        response[2] = 0x31; response[3] = sizeof(vector);
        memcpy(response + 6, vector, sizeof(vector));
    } else {
        const bool version = request[2] == 0x0E;
        response[2] = version ? 0x0F : 0x01;
        response[3] = version ? 6 : 4;
    }
    response_size = 6 + response[3];
    uint16_t checksum = 0;
    for (size_t i = 6; i < response_size; i++) checksum += response[i];
    response[4] = (uint8_t)checksum; response[5] = (uint8_t)(checksum >> 8);
    next_byte_us = now_us + fragment_interval_us;
    return (int)length;
}

int uart_read_bytes(uart_port_t port, void *buffer, uint32_t length, TickType_t timeout)
{
    (void)port;
    uint8_t *out = buffer;
    uint32_t copied = 0;
    // Emulate ESP-IDF's full timeout being reused for each RX fragment.
    while (copied < length) {
        if (response_offset == response_size ||
            next_byte_us - now_us > (int64_t)timeout * 1000) {
            now_us += timeout * 1000LL;
            break;
        }
        if (now_us < next_byte_us) now_us = next_byte_us;
        out[copied++] = response[response_offset++];
        next_byte_us += fragment_interval_us;
    }
    return (int)copied;
}

int main(void)
{
    assert(Camera_Init() == ESP_OK);
    assert(Camera_Init() == ESP_OK && install_calls == 1);
    CamFeature_t features = {0};
    const int64_t intervals[] = {10000, 4000};
    for (size_t i = 0; i < sizeof(intervals) / sizeof(intervals[0]); i++) {
        fragment_interval_us = intervals[i];
        const int64_t start = now_us;
        assert(Camera_ReadMainFeatures(&features) == ESP_ERR_TIMEOUT);
        assert(now_us - start == 30000);
        assert(features.numVectors == 0);
    }
    fragment_interval_us = 1000;
    const int64_t start = now_us;
    assert(Camera_ReadMainFeatures(&features) == ESP_OK);
    assert(now_us - start == 14000 && features.numVectors == 1);
    puts("PASS: real UART wrapper bounds fragmented header/payload reads to one deadline; initialization is idempotent");
    return 0;
}
