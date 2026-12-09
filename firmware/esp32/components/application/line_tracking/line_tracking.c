#include "line_tracking.h"

#include <math.h>
#include <stddef.h>

#define DENOMINATOR_EPSILON 1e-6f
#define LINE_EPSILON 1e-6f
#define LINE_LOST_FRAME_LIMIT 8U

static LineObservation_t observation;
static uint8_t lost_count;

// Homography from image pixels to the calibrated ground plane in mm.
static const float H[3][3] = {
    {2.5795f, 0.1098f, -107.3806f},
    {0.1050f, -2.6157f, 65.0614f},
    {0.0002f, -0.0012f, 1.0f}
};

static bool PixelToMM(float pixel_x, float pixel_y, LinePointMM_t *point)
{
    const float denominator = H[2][0] * pixel_x + H[2][1] * pixel_y + H[2][2];
    if (fabsf(denominator) < DENOMINATOR_EPSILON) {
        return false;
    }
    point->x_mm = (H[0][0] * pixel_x + H[0][1] * pixel_y + H[0][2]) / denominator;
    point->y_mm = (H[1][0] * pixel_x + H[1][1] * pixel_y + H[1][2]) / denominator;
    return isfinite(point->x_mm) && isfinite(point->y_mm);
}

void Line_Init(void)
{
    Camera_Init();
    Line_Reset();
}

void Line_Reset(void)
{
    observation = (LineObservation_t){0};
    lost_count = 0U;
}

void Line_Update(bool track_intersections)
{
    // Keep the last controller error during the existing lost-line grace period.
    LineObservation_t next = {.error = observation.error};
    const esp_err_t result = track_intersections
        ? Camera_getMainFeaturesWithIntersections() : Camera_getMainFeatures();
    if (result != ESP_OK) {
        observation = next;
        return;
    }

    CamFeature_t feature;
    Camera_getFeatures(&feature);
    next.frame_valid = true;
    for (uint8_t i = 0; i < feature.numIntersections; i++) {
        LinePointMM_t point;
        if (PixelToMM(feature.intersections[i].m_x, feature.intersections[i].m_y, &point)) {
            next.intersections[next.intersection_count++] = point;
        }
    }

    if (feature.numVectors == 0U) {
        if (lost_count < LINE_LOST_FRAME_LIMIT) {
            lost_count++;
        }
        next.line_detected = observation.line_detected && lost_count < LINE_LOST_FRAME_LIMIT;
        observation = next;
        return;
    }
    lost_count = 0U;

    const Vector_t *vector = &feature.vectors[0];
    LinePointMM_t p0;
    LinePointMM_t p1;
    if (!PixelToMM(vector->m_x0, vector->m_y0, &p0) ||
        !PixelToMM(vector->m_x1, vector->m_y1, &p1)) {
        observation = next;
        return;
    }

    next.line_detected = true;
    next.vector_valid = true;
    next.vector = (LineVectorMM_t){
        .x0_mm = p0.x_mm, .y0_mm = p0.y_mm,
        .x1_mm = p1.x_mm, .y1_mm = p1.y_mm,
        .index = vector->m_index
    };
    const float delta_x = p1.x_mm - p0.x_mm;
    const float delta_y = p1.y_mm - p0.y_mm;
    if (fabsf(delta_y) >= LINE_EPSILON) {
        next.error.delta_x = p0.x_mm + delta_x / delta_y *
            (TRACKING_POINT_Y_MM - p0.y_mm) - TRACKING_POINT_X_MM;
        next.error.delta_angle = atan2f(delta_x, delta_y);
    }
    observation = next;
}

void Line_GetObservation(LineObservation_t *output)
{
    if (output != NULL) {
        *output = observation;
    }
}
