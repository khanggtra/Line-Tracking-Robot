#include "line_tracking.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "robot.h"

#define UNDISTORT_ITERATIONS  5U
#define DENOMINATOR_EPSILON   1e-6f

#define LINE_EPSILON      1e-6f

volatile static bool isStop = 0;

typedef struct {
    float x_mm;
    float y_mm;
} Point_t;

// Camera intrinsic parameters
static const float FX = 893.1910f;  
static const float FY = 892.8623f;
static const float CX = 39.0f;
static const float CY = 466.6930f;

// Homography matrix
static const float H[3][3] = {
    {2.5795f, 0.1098f, -107.3806f},
    {-0.1050f, 2.6157f, -65.0614f},
    {0.0002f, -0.0012f, 1.0f}
};

Point_t tracking_point;
#define TRACKING_POINT_X_MM 0.0f
#define TRACKING_POINT_Y_MM 0.0f

bool is_line_dectected = 0;

void Line_Init(void){
    Camera_Init();
    tracking_point.x_mm = TRACKING_POINT_X_MM;
    tracking_point.y_mm = TRACKING_POINT_Y_MM;
}

bool Line_isLineDetected(void)
{
    return is_line_dectected;
}
//Transfer pixel coordination to world coordination
static void pixel2mm(uint8_t pixel_x, uint8_t pixel_y, Point_t *point);
static float atan_approx(float z);
//Get error
void Line_getError(Error_t *error){
    if (error == NULL) {
        return;
    }

    error->delta_x = 0.0f;
    error->delta_angle = 0.0f;

    CamFeature_t feature;
    Point_t  P0;
    Point_t P1;
    if (Camera_getMainFeatures() != ESP_OK) {
        is_line_dectected = false;
        return;
    }
    Camera_getFeatures(&feature);
    if(feature.numVectors == 0){ //If lost the line
        is_line_dectected = false;
        return;
    }
    is_line_dectected = true;

    pixel2mm(feature.vectors->m_x0, feature.vectors->m_y0, &P0);
    pixel2mm(feature.vectors->m_x1, feature.vectors->m_y1, &P1);
    
    if(P1.y_mm > TRACKING_POINT_Y_MM) isStop = true;
    float delta_x = P1.x_mm - P0.x_mm;
    float delta_y = P1.y_mm - P0.y_mm;

    if (fabsf(delta_y) < LINE_EPSILON) {
        return;
    }
    
    error->delta_x = P0.x_mm + (delta_x/delta_y)*(TRACKING_POINT_Y_MM - P0.y_mm) - TRACKING_POINT_X_MM; 
    float tana = delta_x / delta_y;
    error->delta_angle = atan_approx(tana);
}
//Set the next turn to track when enter a intersection 
void Line_setNextTurn(int16_t angle){
    Camera_setNextTurn(angle);
}

bool Line_isStopLine(){
    return isStop;
}

static void pixel2mm(uint8_t pixel_x, uint8_t pixel_y, Point_t *point){

    // Step 1: Normalize distorted pixel coordinates
    float xd = ((float)pixel_x - CX) / FX;
    float yd = ((float)pixel_y - CY) / FY;

    // Initial estimate
    float x = xd;
    float y = yd;

    // Step 2: Convert undistorted normalized coordinates
    // back to undistorted pixel coordinates
    float u = FX * x + CX;
    float v = FY * y + CY;

    // Step 4: Apply homography
    float denominator = H[2][0] * u + H[2][1] * v + H[2][2];

    point->x_mm = (H[0][0] * u + H[0][1] * v + H[0][2]) / denominator;

    point->y_mm = (H[1][0] * u + H[1][1] * v + H[1][2]) / denominator;
}

static float atan_approx(float z){
    float abs_z = fabsf(z);
    float result;

    if (abs_z <= 1.0f) {
        float z2 = z * z;

        result = z * (0.999866f
                    - 0.330299f * z2
                    + 0.180141f * z2 * z2
                    - 0.085133f * z2 * z2 * z2
                    + 0.020835f * z2 * z2 * z2 * z2);
    } else {
        float inv_z = 1.0f / z;

        float z2 = inv_z * inv_z;

        float atan_inv = inv_z * (0.999866f
                                - 0.330299f * z2
                                + 0.180141f * z2 * z2
                                - 0.085133f * z2 * z2 * z2
                                + 0.020835f * z2 * z2 * z2 * z2);

        result = (z > 0.0f) ? (M_PI_2 - atan_inv)
                            : (-M_PI_2 - atan_inv);
    }

    return result;
}