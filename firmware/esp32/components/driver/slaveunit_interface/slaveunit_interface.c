#include "slaveunit_interface.h"
#include "spi_interface.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <stddef.h>

static const char *TAG = "STM32_LINK";
static volatile FeedbackData_t Fb_data;
static volatile CommandData_t Cmd_data;

static void PackCommand(uint8_t *buffer, const volatile CommandData_t *data);
static void UnpackFeedback(uint8_t *buffer, volatile FeedbackData_t *data);

void Slave_Init(void){
    esp_err_t err = SPI_Init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "STM32 SPI link is unavailable: %s", esp_err_to_name(err));
    }
}

void Slave_setCommand(CommandData_t data){
    Cmd_data = data;
}
void Slave_getFeedback(FeedbackData_t* data){
    *data = Fb_data;
}
void Slave_ready2Com(void){
    static uint8_t TX_buffer[SPI_FRAME_SIZE] = {0};
    static uint8_t RX_buffer[SPI_FRAME_SIZE] = {0};
    static uint32_t frame_count;
    static int64_t last_log_us;
    static uint8_t previous_button;
    static uint8_t previous_ack;
    static uint16_t previous_speed;
    static int16_t previous_angle;
    static esp_err_t previous_error = ESP_OK;
    PackCommand(TX_buffer, &Cmd_data);
    SPI_setTXdata(TX_buffer);

    esp_err_t err = SPI_Transmit();
    const int64_t now_us = esp_timer_get_time();
    if (err != ESP_OK) {
        if (err != previous_error || now_us - last_log_us >= 1000000LL) {
            ESP_LOGE(TAG, "SPI transfer failed: %s", esp_err_to_name(err));
            last_log_us = now_us;
        }
        previous_error = err;
        return;
    }
    SPI_getRXdata(RX_buffer);
    UnpackFeedback(RX_buffer, &Fb_data);
    frame_count++;

    if (frame_count == 1U || previous_error != ESP_OK ||
        Fb_data.Fb_button_pressed != previous_button ||
        Cmd_data.Cmd_state_updated != previous_ack ||
        Cmd_data.Cmd_speed_reference_rpm != previous_speed ||
        Cmd_data.Cmd_angle_reference_ddeg != previous_angle ||
        now_us - last_log_us >= 1000000LL) {
        ESP_LOGI(TAG, "frame=%lu RX=%02X %02X %02X %02X %02X speed_fb_rpm=%d displacement_fb_mm=%u button=%u TX_ack=%u speed_ref=%u angle_ref=%d ddeg",
                 (unsigned long)frame_count,
                 (unsigned int)RX_buffer[0], (unsigned int)RX_buffer[1],
                 (unsigned int)RX_buffer[2], (unsigned int)RX_buffer[3],
                 (unsigned int)RX_buffer[4],
                 (int)Fb_data.Fb_speed_meassured_rpm,
                 (unsigned int)Fb_data.Fb_displacement_meassured_mm,
                 (unsigned int)Fb_data.Fb_button_pressed,
                 (unsigned int)Cmd_data.Cmd_state_updated,
                 (unsigned int)Cmd_data.Cmd_speed_reference_rpm,
                 (int)Cmd_data.Cmd_angle_reference_ddeg);
        last_log_us = now_us;
    }
    previous_button = Fb_data.Fb_button_pressed;
    previous_ack = Cmd_data.Cmd_state_updated;
    previous_speed = Cmd_data.Cmd_speed_reference_rpm;
    previous_angle = Cmd_data.Cmd_angle_reference_ddeg;
    previous_error = ESP_OK;
}

static void PackCommand(uint8_t *buffer, const volatile CommandData_t *data){
    if ((buffer == NULL)||(data == NULL)){
        return;
    }
    uint16_t angle_raw = (uint16_t)data->Cmd_angle_reference_ddeg;
    buffer[0] = (uint8_t)(data->Cmd_speed_reference_rpm & 0xFFU);
    buffer[1] = (uint8_t)((data->Cmd_speed_reference_rpm >> 8) & 0xFFU);
    buffer[2] = (uint8_t)(angle_raw & 0xFFU);
    buffer[3] = (uint8_t)((angle_raw >> 8) & 0xFFU);
    buffer[4] = data->Cmd_state_updated;
}
static void UnpackFeedback(uint8_t *buffer, volatile FeedbackData_t *data){
    if ((buffer == NULL)||(data == NULL)){
        return;
    }
    data->Fb_displacement_meassured_mm =
        (uint16_t)buffer[2] | ((uint16_t)buffer[3] << 8);
    uint16_t speed_raw = (uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8);
    data->Fb_speed_meassured_rpm =
        speed_raw <= INT16_MAX
            ? (int16_t)speed_raw
            : (int16_t)((int32_t)speed_raw - ((int32_t)UINT16_MAX + 1));
    data->Fb_button_pressed = buffer[4];
}
