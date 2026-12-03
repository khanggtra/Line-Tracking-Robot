#ifndef OUTPUT_H
#define OUTPUT_H

#include <stdint.h>

typedef struct{
    uint16_t speed_reference_rpm;
    int16_t angle_c_ddegrees;
    uint8_t state_updated;
}Output_t;


void Output_Init(void);
void Output_setSpeed(uint16_t speed_reference_rpm);
void Output_setAngle(int16_t angle_c_ddegrees);
void Output_setStateUpdated(uint8_t state_updated);
void Output_runOutput(void);
// Stage zero references; the scheduler transmits them in its output phase.
void Output_stopOutput(void);

#endif /*OUTPUT_H*/
