#include "output.h"
#include "slaveunit_interface.h"

static CommandData_t pending_command;

void Output_Init(void)
{
    pending_command = (CommandData_t){0};
    (void)Slave_Init();
}

void Output_setSpeed(uint16_t speed_reference_rpm)
{
    pending_command.Cmd_speed_reference_rpm = speed_reference_rpm;
}

void Output_setAngle(int16_t angle_c_ddegrees)
{
    pending_command.Cmd_angle_reference_ddeg = angle_c_ddegrees;
}

void Output_setStateUpdated(uint8_t state_updated)
{
    pending_command.Cmd_state_updated = state_updated;
}

void Output_runOutput(void)
{
    (void)Slave_Exchange(&pending_command);
}

void Output_stopOutput(void)
{
    pending_command.Cmd_speed_reference_rpm = 0;
    pending_command.Cmd_angle_reference_ddeg = 0;
}
