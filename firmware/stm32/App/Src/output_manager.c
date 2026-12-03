#include "output_manager.h"
#include "motor_driver.h"
#include "rcservo_driver.h"

static Output_t output;

void Output_Init(void) {
    // Initialize the motor driver
    MD_init();
    // Initialize the RC servo driver
    RS_init();

    Output_setDCmotorduty(0); // Set initial motor duty cycle to 0
    Output_setRCservoangle(0); // Set initial RC servo angle to 0 degrees
    Output_runOutput(); // Run the output to apply the initial settings
}

void Output_setDCmotorduty(int32_t duty) {
    output.motor_duty = duty; // Set the motor duty cycle
}

void Output_setRCservoangle(uint32_t angle) {
    output.servo_angle = angle; // Set the RC servo angle
}



void Output_runOutput(void) {
    // Set the motor duty cycle
    MD_setduty(output.motor_duty);
    // Set the RC servo angle
    RS_setangle(output.servo_angle);
}