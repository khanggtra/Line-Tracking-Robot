#ifndef OUTPUT_MANAGER_H
#define OUTPUT_MANAGER_H

#include <stdint.h>

typedef struct {
    int32_t motor_duty; // Duty cycle for the motor driver
    uint32_t servo_angle; // Angle for the RC servo driver
}Output_t;

void Output_Init(void); // Initialize the peripherals (motor driver and RC servo driver)

void Output_setDCmotorduty(int32_t duty); // Set the duty cycle for the DC motor

void Output_setRCservoangle(uint32_t angle); // Set the angle for the RC servo

void Output_runOutput(void); // Run the output by setting the motor duty cycle and RC servo angle



#endif /* OUTPUT_MANAGER_H */