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
    bool frame_new; // Consumed once; cached reads do not advance mission filters.
    bool line_detected;
    bool vector_valid;
    bool intersections_valid; // Presence is known; coordinates may still be unavailable.
    bool intersections_new;
    bool intersections_present;
    int8_t camera_lamp_on;
    uint32_t frame_sequence;
    int64_t frame_time_us;
    int64_t vector_time_us;
    int64_t intersection_time_us;
    int64_t intersection_observed_time_us;
    Error_t error; // EMA-filtered steering errors; vector coordinates stay unfiltered.
    LineVectorMM_t vector;
    uint8_t intersection_count;
    LinePointMM_t intersections[CAMERA_MAX_INTERSECTIONS];
} LineObservation_t;

void Line_Init(void);
void Line_Reset(void);
// Read/convert a nonblocking camera snapshot; no UART operations here.
void Line_Update(bool track_intersections);
void Line_GetObservation(LineObservation_t *output);

#endif /*LINE_TRACKING_H*/
