#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "output.h"
#include "slaveunit_interface.h"
#include "spi_interface.h"

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); exit(1); \
} } while (0)

static uint8_t sent[SPI_FRAME_SIZE];
static uint8_t received[SPI_FRAME_SIZE];
static esp_err_t transfer_result = ESP_OK;
static unsigned int transfer_calls;

esp_err_t SPI_Init(void) { return ESP_OK; }
esp_err_t SPI_Transfer(const uint8_t *tx, uint8_t *rx)
{
    transfer_calls++;
    memcpy(sent, tx, sizeof(sent));
    memcpy(rx, received, sizeof(received));
    return transfer_result;
}

int main(void)
{
    Output_Init();
    Output_setSpeed(1500);
    Output_setAngle(-123);
    Output_setStateUpdated(1);
    CHECK(transfer_calls == 0);

    // Measured -600 RPM, displacement 0x1234 mm, button pressed.
    const uint8_t response[] = {0xA8, 0xFD, 0x34, 0x12, 0x01};
    memcpy(received, response, sizeof(received));
    Output_runOutput();
    const uint8_t expected[] = {0xDC, 0x05, 0x85, 0xFF, 0x01};
    CHECK(transfer_calls == 1);
    CHECK(memcmp(sent, expected, sizeof(sent)) == 0);

    FeedbackData_t feedback;
    Slave_getFeedback(&feedback);
    CHECK(feedback.Fb_speed_meassured_rpm == -600);
    CHECK(feedback.Fb_displacement_meassured_mm == 0x1234);
    CHECK(feedback.Fb_button_pressed == 1);

    Output_stopOutput();
    CHECK(transfer_calls == 1);
    Output_runOutput();
    const uint8_t stopped[] = {0, 0, 0, 0, 1};
    CHECK(transfer_calls == 2);
    CHECK(memcmp(sent, stopped, sizeof(sent)) == 0);

    // A failed transfer must keep the last complete feedback snapshot.
    memset(received, 0, sizeof(received));
    transfer_result = ESP_FAIL;
    const CommandData_t command = {0};
    CHECK(Slave_Exchange(&command) == ESP_FAIL);
    Slave_getFeedback(&feedback);
    CHECK(feedback.Fb_speed_meassured_rpm == -600);
    CHECK(feedback.Fb_displacement_meassured_mm == 0x1234);
    CHECK(feedback.Fb_button_pressed == 1);

    transfer_result = ESP_OK;
    received[0] = 0;
    received[1] = 0x80;
    received[2] = received[3] = 0xFF;
    CHECK(Slave_Exchange(&command) == ESP_OK);
    Slave_getFeedback(&feedback);
    CHECK(feedback.Fb_speed_meassured_rpm == INT16_MIN);
    CHECK(feedback.Fb_displacement_meassured_mm == UINT16_MAX);

    received[0] = 0xFF;
    received[1] = 0x7F;
    CHECK(Slave_Exchange(&command) == ESP_OK);
    Slave_getFeedback(&feedback);
    CHECK(feedback.Fb_speed_meassured_rpm == INT16_MAX);

    CHECK(Slave_Exchange(NULL) == ESP_ERR_INVALID_ARG);
    Slave_getFeedback(NULL);
    puts("PASS: staged commands, 5-byte SPI format, signed RPM, ACK and failed-transfer feedback");
    return 0;
}
