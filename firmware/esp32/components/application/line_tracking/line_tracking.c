#include "line_tracking.h"
#include "line_tracking_config.h"
#include "camera_service.h"
#include "esp_timer.h"

#include <math.h>
#include <stddef.h>

#define DENOMINATOR_EPSILON 1e-6f
#define LINE_EPSILON 1e-6f

static LineObservation_t observation;
static uint8_t lost_count;
static uint32_t last_frame_sequence;
static uint32_t last_intersection_sequence;

static bool IsFresh(int64_t timestamp_us, int64_t now_us)
{
    return timestamp_us > 0 && now_us >= timestamp_us &&
        now_us - timestamp_us <= LINE_SAMPLE_MAX_AGE_US;
}

// Homography from image pixels to the calibrated ground plane in mm.
static const float H[3][3] = {
    {2.8039f, 0.0034f, -105.0639f},
    {0.0045f, -2.7443f, 74.3518f},
    {0.0000f, 0.0006f, 1.0f}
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

static bool UpdateVector(LineObservation_t *next, const CamFeature_t *feature,
                         int64_t frame_time_us)
{
    if (feature->numVectors == 0) return false;
    const Vector_t *vector = &feature->vectors[0];
    LinePointMM_t p0, p1;
    if (!PixelToMM(vector->m_x0, vector->m_y0, &p0) ||
        !PixelToMM(vector->m_x1, vector->m_y1, &p1)) return false;
    next->vector_valid = true;
    next->vector_time_us = frame_time_us;
    next->vector = (LineVectorMM_t){
        .x0_mm = p0.x_mm, .y0_mm = p0.y_mm,
        .x1_mm = p1.x_mm, .y1_mm = p1.y_mm,
        .index = vector->m_index
    };
    const float delta_x = p1.x_mm - p0.x_mm;
    const float delta_y = p1.y_mm - p0.y_mm;
    if (fabsf(delta_y) >= LINE_EPSILON) {
        next->error.delta_x = p0.x_mm + delta_x / delta_y *
            (TRACKING_POINT_Y_MM - p0.y_mm) - TRACKING_POINT_X_MM;
        next->error.delta_angle = atan2f(delta_x, delta_y);
    }
    return true;
}

void Line_Init(void)
{
    Line_Reset();
}

void Line_Reset(void)
{
    CameraServiceSnapshot_t camera;
    CameraService_GetSnapshot(&camera);
    observation = (LineObservation_t){.camera_lamp_on = -1};
    last_frame_sequence = camera.frame_sequence;
    last_intersection_sequence = camera.intersection_sequence;
    lost_count = 0U;
    // Mission reset discards old events, but can retain a recent steering
    // measurement while waiting for the next asynchronous frame.
    if (IsFresh(camera.frame_time_us, esp_timer_get_time()) &&
        UpdateVector(&observation, &camera.main_features, camera.frame_time_us)) {
        observation.frame_valid = observation.line_detected = true;
        observation.frame_time_us = camera.frame_time_us;
        observation.frame_sequence = camera.frame_sequence;
    }
}

void Line_Update(bool track_intersections)
{
    CameraService_SetIntersectionTracking(track_intersections);
    CameraServiceSnapshot_t camera;
    CameraService_GetSnapshot(&camera);
    const int64_t now_us = esp_timer_get_time();
    LineObservation_t next = observation;
    next.frame_new = camera.frame_sequence != last_frame_sequence;
    const bool new_intersections = camera.intersection_sequence != last_intersection_sequence;
    last_frame_sequence = camera.frame_sequence;
    last_intersection_sequence = camera.intersection_sequence;
    next.camera_lamp_on = camera.lamp_state;

    const CamFeature_t *feature = &camera.main_features;
    if (next.frame_new) {
        next.frame_time_us = camera.frame_time_us;
        next.frame_sequence = camera.frame_sequence;
        next.vector_valid = false;
        if (feature->numVectors == 0U) {
            if (lost_count < LINE_LOST_FRAME_LIMIT) lost_count++;
        } else if (UpdateVector(&next, feature, camera.frame_time_us)) {
            lost_count = 0U;
        }
    }

    if (new_intersections) {
        next.intersection_count = 0;
        next.intersection_time_us = camera.intersection_time_us;
        for (uint8_t i = 0; i < camera.intersection_features.numIntersections; i++) {
            LinePointMM_t point;
            if (PixelToMM(camera.intersection_features.intersections[i].m_x,
                          camera.intersection_features.intersections[i].m_y, &point)) {
                next.intersections[next.intersection_count++] = point;
            }
        }
    }

    next.frame_valid = IsFresh(next.frame_time_us, now_us);
    next.line_detected = IsFresh(next.vector_time_us, now_us) &&
        lost_count < LINE_LOST_FRAME_LIMIT;
    next.vector_valid = next.vector_valid && next.line_detected && next.frame_valid;
    next.frame_new = next.frame_new && next.frame_valid;

    // MAIN's presence flag is independent of its one-shot intersection event.
    // Prefer the most recent confirmed presence; an ALL error never means clear.
    const bool main_presence_known = next.frame_valid &&
        (feature->numVectors > 0 || feature->numIntersections > 0);
    const bool all_presence_known = IsFresh(camera.intersection_time_us, now_us);
    const bool use_main = main_presence_known &&
        (!all_presence_known || camera.frame_time_us >= camera.intersection_time_us);
    next.intersections_valid = main_presence_known || all_presence_known;
    next.intersections_new = use_main ? next.frame_new : new_intersections;
    next.intersections_new = next.intersections_new && next.intersections_valid;
    next.intersection_observed_time_us = use_main
        ? camera.frame_time_us : camera.intersection_time_us;
    next.intersections_present = use_main
        ? feature->numIntersections > 0 || (feature->numVectors > 0 &&
            (feature->vectors[0].m_flags & CAMERA_VECTOR_FLAG_INTERSECTION_PRESENT))
        : camera.intersection_features.numIntersections > 0;
    if (!next.intersections_valid || !next.intersections_present ||
        !IsFresh(next.intersection_time_us, now_us)) {
        next.intersection_count = 0;
    }
    observation = next;
}

void Line_GetObservation(LineObservation_t *output)
{
    if (output != NULL) {
        *output = observation;
    }
}
