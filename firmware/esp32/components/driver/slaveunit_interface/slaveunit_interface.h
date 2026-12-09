#ifndef SLAVEUNIT_INTERFACE_H
#define SLAVEUNIT_INTERFACE_H

#include <stdint.h>
#include "esp_err.h"

typedef struct{
    int16_t Fb_speed_meassured_rpm;
    uint16_t Fb_displacement_meassured_mm; //Because the range of displacement is 0 mm to 5700 mm < 16bit
    uint8_t Fb_button_pressed; //0: not pressed, 1: pressed
}FeedbackData_t;

typedef struct{
    uint16_t Cmd_speed_reference_rpm;
    int16_t Cmd_angle_reference_ddeg; //The range of angle is -900 (-90.0 degrees) to 900 (90.0 degrees) <16bit
    uint8_t Cmd_state_updated; //0: not updated, 1: updated
}CommandData_t;

esp_err_t Slave_Init(void);
// Exchange one command frame and atomically publish successful feedback.
esp_err_t Slave_Exchange(const CommandData_t *command);
void Slave_getFeedback(FeedbackData_t* data); //Get displacement (mm) and update in Sampling module

#endif /*SLAVEUNIT_INTERFACE_H*/
