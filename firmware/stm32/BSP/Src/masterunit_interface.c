#include "masterunit_interface.h"
#include "SPI_interface.h"
#include <stdint.h>

static volatile FeedbackData_t Fb_data;
static volatile CommandData_t Cmd_data;
static uint8_t state_updated_pending;

void MasterUnit_Init(){
    state_updated_pending = 0U;
    SPIInterface_Init();
}

void MasterUnit_getCommand(CommandData_t *data){
    *data = Cmd_data;
}

bool MasterUnit_takeStateUpdated(void){
    const bool pending = state_updated_pending != 0U;
    state_updated_pending = 0U;
    return pending;
}

void MasterUnit_setFeedback(FeedbackData_t data){
    Fb_data = data;
}
static void PackFeedback(uint8_t *buffer, const volatile FeedbackData_t *data);
static void UnpackCommand(uint8_t *buffer, volatile CommandData_t *data);

void MasterUnit_Ready2Com(){
    static uint8_t TX_buffer[SPI_FRAME_SIZE] = {0};
    static uint8_t RX_buffer[SPI_FRAME_SIZE] = {0};
    PackFeedback(TX_buffer, &Fb_data);
    SPIInterface_setTXdata(TX_buffer);

    SPIInterface_Process();
    if (SPIInterface_getRXdata(RX_buffer)) {
        UnpackCommand(RX_buffer, &Cmd_data);
        if (Cmd_data.Cmd_state_updated != 0U) {
            state_updated_pending = 1U;
        }
    }
}

static void PackFeedback(uint8_t *buffer, const volatile FeedbackData_t *data){
    if ((buffer == NULL)||(data == NULL)){
        return;
    }
    uint16_t speed_raw = (uint16_t)data->Fb_speed_meassured_rpm;
    buffer[0] = (uint8_t)(speed_raw & 0xFFU);
    buffer[1] = (uint8_t)((speed_raw >> 8) & 0xFFU);
    buffer[2] = (uint8_t)(data->Fb_displacement_meassured_mm & 0xFFU); //H8bit L8bit & 0000 0000 1111 1111 = 0x0000 
    buffer[3] = (uint8_t)((data->Fb_displacement_meassured_mm >> 8) & 0xFFU);
    buffer[4] = data->Fb_button_pressed;
}
static void UnpackCommand(uint8_t *buffer, volatile CommandData_t *data){
    if ((buffer == NULL)||(data == NULL)){
        return;
    }
    data->Cmd_speed_reference_rpm = ((uint16_t)buffer[0]|(uint16_t)buffer[1]<<8);
    uint16_t angle_raw = (uint16_t)buffer[2] | ((uint16_t)buffer[3] << 8);
    data->Cmd_angle_reference_ddeg =
        angle_raw <= INT16_MAX
            ? (int16_t)angle_raw
            : (int16_t)((int32_t)angle_raw - ((int32_t)UINT16_MAX + 1));
    data->Cmd_state_updated = buffer[4];
}

