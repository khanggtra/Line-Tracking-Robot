#ifndef MASTERUNIT_INTERFACE_H
#define MASTERUNIT_INTERFACE_H

#include <stdint.h>
#include "SPI_interface.h"


typedef struct{
    int16_t Fb_speed_meassured_rpm;
    uint16_t Fb_displacement_meassured_mm; //Because the range of displacement is 0 mm to 5700 mm < 16bit
    uint8_t Fb_button_pressed; //0: not pressed, 1: pressed}FeedbackData_t;
}FeedbackData_t;

typedef struct{
    uint16_t Cmd_speed_reference_rpm; //The range of speed is 0 mm/s to 1200 mm/s < 16bit
    int16_t Cmd_angle_reference_ddeg; //The range of angle is -900 (-90.0 degrees) to 900 (90.0 degrees) <16bit 
    uint8_t Cmd_state_updated; //1: ESP32 acknowledges the pending button event
}CommandData_t;



void MasterUnit_Init(void); // Initialize the master unit interface
void MasterUnit_Ready2Com(void); //Ready to communicate
void MasterUnit_getCommand(CommandData_t *data); //get the received data
bool MasterUnit_takeStateUpdated(void); // Consume a fresh button acknowledgement once.
void MasterUnit_setFeedback(FeedbackData_t data); //set the transmited data
#endif /* MASTERUNIT_INTERFACE_H */
