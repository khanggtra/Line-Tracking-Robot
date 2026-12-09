#include "slaveunit_interface.h"
#include "spi_interface.h"
#include "freertos/FreeRTOS.h"

#include <stddef.h>

static FeedbackData_t feedback;
static portMUX_TYPE feedback_mux = portMUX_INITIALIZER_UNLOCKED;

esp_err_t Slave_Init(void)
{
    return SPI_Init();
}

void Slave_getFeedback(FeedbackData_t *data)
{
    if (data == NULL) {
        return;
    }
    portENTER_CRITICAL(&feedback_mux);
    *data = feedback;
    portEXIT_CRITICAL(&feedback_mux);
}

esp_err_t Slave_Exchange(const CommandData_t *command)
{
    if (command == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint16_t angle_raw = (uint16_t)command->Cmd_angle_reference_ddeg;
    const uint8_t tx[SPI_FRAME_SIZE] = {
        (uint8_t)command->Cmd_speed_reference_rpm,
        (uint8_t)(command->Cmd_speed_reference_rpm >> 8),
        (uint8_t)angle_raw,
        (uint8_t)(angle_raw >> 8),
        command->Cmd_state_updated
    };
    uint8_t rx[SPI_FRAME_SIZE];
    const esp_err_t err = SPI_Transfer(tx, rx);
    if (err != ESP_OK) {
        return err;
    }

    const uint16_t speed_raw = (uint16_t)rx[0] | ((uint16_t)rx[1] << 8);
    const FeedbackData_t next = {
        .Fb_speed_meassured_rpm = speed_raw <= INT16_MAX
            ? (int16_t)speed_raw
            : (int16_t)((int32_t)speed_raw - ((int32_t)UINT16_MAX + 1)),
        .Fb_displacement_meassured_mm = (uint16_t)rx[2] | ((uint16_t)rx[3] << 8),
        .Fb_button_pressed = rx[4]
    };
    portENTER_CRITICAL(&feedback_mux);
    feedback = next;
    portEXIT_CRITICAL(&feedback_mux);
    return ESP_OK;
}
