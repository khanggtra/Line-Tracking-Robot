#ifndef LINE_TRACKING_H
#define LINE_TRACKING_H

#include "camera_interface.h"
#include "esp_err.h"
#include <stdbool.h>

#define TRACKING_POINT_X_MM 0.0f
#define TRACKING_POINT_Y_MM 0.0f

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

typedef struct {
    float x_mm;
    float y_mm;
} LinePointMM_t;

// Observation from the latest camera update. No mission state is changed here.
typedef struct {
    bool frame_valid;
    bool line_detected;
    bool vector_valid;
    Error_t error;
    LineVectorMM_t vector;
    uint8_t intersection_count;
    LinePointMM_t intersections[CAMERA_MAX_INTERSECTIONS];
} LineObservation_t;

void Line_Init(void);
void Line_Reset(void);
// Acquire and convert camera data once per scheduler sampling phase.
void Line_Update(bool track_intersections);
void Line_GetObservation(LineObservation_t *output);

#endif /*LINE_TRACKING_H*/
