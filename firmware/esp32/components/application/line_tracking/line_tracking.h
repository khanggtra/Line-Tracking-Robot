#ifndef LINE_TRACKING_H
#define LINE_TRACKING_H

#include "camera_interface.h"
#include "esp_err.h"
#include <stdbool.h>

typedef struct{
    float delta_x;
    float delta_angle;
} Error_t;

typedef struct {
    float x0_mm;
    float y0_mm;
    float x1_mm;
    float y1_mm;
    uint8_t index;
} LineVectorMM_t;

typedef enum{
    MOVING_TO_LOAD = 0,
    APPROACHING_LOAD,
    ARRIVED_AT_LOAD,
    LOADING,
    MOVE_TO_INTERSECTION,
    MOVING_TO_DEST,
    APPROACHING_DEST,
    ARRIVED_AT_DEST
}Routine_t;

void Line_Init(void);
void Line_Reset(void);
bool Line_isLineDetected(void); //check if line is detected.
void Line_getError(Error_t *error);
bool Line_getVectorMM(LineVectorMM_t *vector);
void Line_setDefaultTurn(int16_t angle);
esp_err_t Line_setNextTurn(int16_t angle); //Set the next turn to track when enter a intersection
Routine_t Line_GetRoute(void);
void Line_SetRoute(Routine_t new_route);

#endif /*LINE_TRACKING_H*/
