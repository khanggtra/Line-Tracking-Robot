#include "output.h"
#include "slaveunit_interface.h"
#include "controller.h"

Output_t output_signal;

void Output_Init(void){
    Slave_Init();
    Output_setAngle(0);
    Output_setSpeed(0);
    Output_runOutput();
}

void Output_setSpeed(uint16_t speed_reference_rpm){
    output_signal.speed_reference_rpm = speed_reference_rpm;
}
void Output_setAngle(int16_t angle_c_ddegrees){
    output_signal.angle_c_ddegrees = angle_c_ddegrees;
}


void Output_runOutput(void){
    CommandData_t cmd = {0};
    cmd.Cmd_speed_reference_rpm = output_signal.speed_reference_rpm;
    cmd.Cmd_angle_reference_ddeg = output_signal.angle_c_ddegrees;
    Slave_setCommand(cmd);
    Slave_ready2Com();
}

void Output_stopOutput(void){
    output_signal.speed_reference_rpm = 0;
    output_signal.angle_c_ddegrees = 0;
    Output_runOutput();
}