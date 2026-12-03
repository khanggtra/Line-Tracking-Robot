#include "output.h"
#include "slaveunit_interface.h"

Output_t output_signal;

void Output_Init(void){
    Slave_Init();
    Output_setAngle(0);
    Output_setSpeed(0);
    output_signal.state_updated = 0U;
}

void Output_setSpeed(uint16_t speed_reference_rpm){
    output_signal.speed_reference_rpm = speed_reference_rpm;
}
void Output_setAngle(int16_t angle_c_ddegrees){
    output_signal.angle_c_ddegrees = angle_c_ddegrees;
}

void Output_setStateUpdated(uint8_t state_updated){
    output_signal.state_updated = state_updated;
}

void Output_runOutput(void){
    CommandData_t cmd = {0};
    cmd.Cmd_speed_reference_rpm = output_signal.speed_reference_rpm;
    cmd.Cmd_angle_reference_ddeg = output_signal.angle_c_ddegrees;
    cmd.Cmd_state_updated = output_signal.state_updated;
    Slave_setCommand(cmd);
    Slave_ready2Com();
}

void Output_stopOutput(void){
    output_signal.speed_reference_rpm = 0;
    output_signal.angle_c_ddegrees = 0;
}
