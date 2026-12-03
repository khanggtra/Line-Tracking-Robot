#ifndef LINE_TRACKING_H
#define LINE_TRACKING_H

#include "camera_interface.h"
#include "esp_err.h"
#include <stdbool.h>

typedef struct{
    float delta_x;
    float delta_angle;
} Error_t;


void Line_Init(void);
void Line_Reset(void);
bool Line_isLineDetected(void); //check if line is detected.
void Line_getError(Error_t *error);
void Line_setNextTurn(int16_t angle); //Set the next turn to track when enter a intersection 
bool Line_isEndLine();

#endif /*LINE_TRACKING_H*/