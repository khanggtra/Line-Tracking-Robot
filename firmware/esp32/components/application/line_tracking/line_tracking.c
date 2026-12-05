#include "line_tracking.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define UNDISTORT_ITERATIONS  5U
#define DENOMINATOR_EPSILON   1e-6f

#define LINE_EPSILON      1e-6f
#define LINE_LOST_FRAME_LIMIT 8




volatile static bool isEndline = 0;


// Camera intrinsic parameters
static const float FX = 893.1910f;  
static const float FY = 892.8623f;
static const float CX = 39.0f;
static const float CY = 26.0f;

// Homography matrix
static const float H[3][3] = {
    {2.5795f, 0.1098f, -107.3806f},
    {0.1050f, -2.6157f, 65.0614f},
    {0.0002f, -0.0012f, 1.0f}
};
typedef struct {
    float x_mm;
    float y_mm;
} Point_t;
Point_t tracking_point;
#define TRACKING_POINT_X_MM 0.0f
#define TRACKING_POINT_Y_MM 0.0f

bool is_line_dectected = 0;
static int lost_count = 0;
static LineVectorMM_t line_vector_mm;
static bool line_vector_valid = false;
void Line_Init(void){
    Camera_Init();
    Line_Reset();
    tracking_point.x_mm = TRACKING_POINT_X_MM;
    tracking_point.y_mm = TRACKING_POINT_Y_MM;
}

void Line_Reset(void){
    line_vector_valid = false;
    isEndline = false;
    is_line_dectected = false;
    lost_count = 0; //Reset the lost line counter
}

bool Line_isLineDetected(void)
{
    return is_line_dectected;
}
//Transfer pixel coordination to world coordination
static void pixel2mm(Point_t *point_pixel, Point_t *point_mm);
//Get error
Error_t error;
void Line_getError(Error_t *error){
    // End-of-line status belongs to this sample, including failed reads.
    isEndline = false;
    line_vector_valid = false;
    CamFeature_t feature;
    Point_t P0_pixel;
    Point_t P1_pixel;
    Point_t  P0_mm;
    Point_t P1_mm;
    if (Camera_getMainFeatures() != ESP_OK) {
        is_line_dectected = false;
        return;
    }
    Camera_getFeatures(&feature);
    if(feature.numVectors == 0){ //If lost the line
        if (lost_count < LINE_LOST_FRAME_LIMIT) {
            lost_count++;
        }
        if(lost_count >= LINE_LOST_FRAME_LIMIT){
            is_line_dectected = false;
        }
        return;
    }
    else{
        lost_count = 0; //Reset the lost line counter
    }
    is_line_dectected = true;
    P0_pixel.x_mm = feature.vectors->m_x0;
    P0_pixel.y_mm = feature.vectors->m_y0;
    pixel2mm(&P0_pixel, &P0_mm);
    P1_pixel.x_mm = feature.vectors->m_x1;
    P1_pixel.y_mm = feature.vectors->m_y1;
    pixel2mm(&P1_pixel, &P1_mm);

    if (!isfinite(P0_mm.x_mm) || !isfinite(P0_mm.y_mm) ||
        !isfinite(P1_mm.x_mm) || !isfinite(P1_mm.y_mm)) {
        is_line_dectected = false;
        return;
    }

    // Publish the same converted endpoints used by the controller's errors.
    line_vector_mm = (LineVectorMM_t){
        .x0_mm = P0_mm.x_mm,
        .y0_mm = P0_mm.y_mm,
        .x1_mm = P1_mm.x_mm,
        .y1_mm = P1_mm.y_mm,
        .index = feature.vectors[0].m_index
    };
    line_vector_valid = true;

    isEndline = (P1_mm.y_mm < TRACKING_POINT_Y_MM);
    float delta_x = P1_mm.x_mm - P0_mm.x_mm;
    float delta_y = P1_mm.y_mm - P0_mm.y_mm;

    if (fabsf(delta_y) < LINE_EPSILON) {
        return;
    }

    error->delta_x = P0_mm.x_mm + (delta_x/delta_y)*(TRACKING_POINT_Y_MM - P0_mm.y_mm) - TRACKING_POINT_X_MM;
    error->delta_angle = atan2f(delta_x, delta_y);
}

bool Line_getVectorMM(LineVectorMM_t *vector){
    if (vector == NULL || !line_vector_valid) {
        return false;
    }

    *vector = line_vector_mm;
    return true;
}

//Set the next turn to track when enter a intersection 
void Line_setNextTurn(int16_t angle){
    Camera_setNextTurn(angle);
}

bool Line_isEndLine(){
    return isEndline;
}

static void pixel2mm(Point_t *point_pixel, Point_t *point_mm){

    // Step 1: Normalize distorted pixel coordinates
    float xd = ((float)point_pixel->x_mm - CX) / FX;
    float yd = ((float)point_pixel->y_mm - CY) / FY;

    // Initial estimate
    float x = xd;
    float y = yd;

    // Step 2: Convert undistorted normalized coordinates
    // back to undistorted pixel coordinates
    float u = FX * x + CX;
    float v = FY * y + CY;

    // Step 4: Apply homography
    float denominator = H[2][0] * u + H[2][1] * v + H[2][2];

    point_mm->x_mm = (H[0][0] * u + H[0][1] * v + H[0][2]) / denominator;

    point_mm->y_mm = (H[1][0] * u + H[1][1] * v + H[1][2]) / denominator;
}
