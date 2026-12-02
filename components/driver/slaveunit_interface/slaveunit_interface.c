#include "slaveunit_interface.h"
#include "spi_interface.h"
#include <stddef.h>

static volatile FeedbackData_t Fb_data;
static volatile CommandData_t Cmd_data;

static void PackCommand(uint8_t *buffer, const volatile CommandData_t *data);
static void UnpackFeedback(uint8_t *buffer, volatile FeedbackData_t *data);

void Slave_Init(void){
    SPI_Init();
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
    PackCommand(TX_buffer, &Cmd_data);
    SPI_setTXdata(TX_buffer);

    SPI_Transmit();
    SPI_getRXdata(RX_buffer);
    UnpackFeedback(RX_buffer, &Fb_data);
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