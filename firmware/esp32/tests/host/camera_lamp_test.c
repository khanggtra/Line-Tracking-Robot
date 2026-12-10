#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "camera_interface.h"
#include "uart_interface.h"

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); exit(1); \
} } while (0)

static int64_t now_us = 1000;
static uint8_t response[16];
static size_t response_size, response_offset;
static uint8_t lamp_request[6];
static bool fail_send, reject_lamp, corrupt_reply;
static unsigned int lamp_calls;

int64_t esp_timer_get_time(void) { return now_us; }
void vTaskDelay(uint32_t ticks) { now_us += (int64_t)ticks * 1000; }
esp_err_t UART_Init(void) { return ESP_OK; }

int UART_Transmit(const uint8_t *data, size_t length)
{
    if (fail_send) return -1;
    response_offset = 0;
    const bool version = data[2] == 0x0E;
    const bool lamp = data[2] == 0x16;
    if (lamp) {
        CHECK(length == sizeof(lamp_request));
        memcpy(lamp_request, data, length);
        lamp_calls++;
    }
    const uint8_t payload_length = version ? 6 : 4;
    memset(response, 0, sizeof(response));
    response[0] = 0xAF;
    response[1] = 0xC1;
    response[2] = version ? 0x0F : 0x01;
    response[3] = payload_length;
    uint16_t checksum = 0;
    if (lamp && reject_lamp) {
        memset(response + 6, 0xFF, 4);
        checksum = 4 * 0xFF;
    }
    response[4] = (uint8_t)checksum;
    response[5] = (uint8_t)(checksum >> 8);
    if (lamp && corrupt_reply) response[4] ^= 1;
    response_size = 6 + payload_length;
    return (int)length;
}

int UART_Receive(uint8_t *data, size_t length, uint32_t timeout_ms)
{
    const size_t remaining = response_size - response_offset;
    if (remaining == 0) {
        now_us += (int64_t)timeout_ms * 1000;
        return 0;
    }
    if (length > remaining) length = remaining;
    memcpy(data, response + response_offset, length);
    response_offset += length;
    return (int)length;
}

int main(void)
{
    CHECK(Camera_GetLampState() == -1);
    CHECK(Camera_SetLamp(true) == ESP_ERR_INVALID_STATE && lamp_calls == 0);
    Camera_Init();
    CHECK(lamp_calls == 1 && Camera_GetLampState() == (int8_t)LAMP_STATE);

    CHECK(Camera_SetLamp(true) == ESP_OK);
    const uint8_t on[] = {0xAE, 0xC1, 0x16, 2, 1, 0};
    CHECK(memcmp(lamp_request, on, sizeof(on)) == 0);
    CHECK(Camera_GetLampState() == 1);
    CHECK(Camera_SetLamp(false) == ESP_OK);
    const uint8_t off[] = {0xAE, 0xC1, 0x16, 2, 0, 0};
    CHECK(memcmp(lamp_request, off, sizeof(off)) == 0);
    CHECK(Camera_GetLampState() == 0);

    reject_lamp = true;
    CHECK(Camera_SetLamp(true) == ESP_FAIL && Camera_GetLampState() == -1);
    reject_lamp = false;
    CHECK(Camera_SetLamp(true) == ESP_OK && Camera_GetLampState() == 1);
    corrupt_reply = true;
    CHECK(Camera_SetLamp(false) == ESP_ERR_INVALID_CRC && Camera_GetLampState() == -1);
    corrupt_reply = false;
    fail_send = true;
    CHECK(Camera_SetLamp(true) == ESP_FAIL && Camera_GetLampState() == -1);
    puts("PASS: Pixy2 illumination packets, initialization, ACK, rejection and invalid checksum");
    return 0;
}
