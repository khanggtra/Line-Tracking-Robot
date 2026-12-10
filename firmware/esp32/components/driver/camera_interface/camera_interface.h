#ifndef CAMERA_INTERFACE_H
#define CAMERA_INTERFACE_H
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>


#define CAMERA_MAX_VECTORS          16
#define CAMERA_MAX_INTERSECTIONS    1
#define CAMERA_MAX_INT_LINES        8

#define CAMERA_FEATURE_VECTOR       0x01
#define CAMERA_FEATURE_INTERSECTION 0x02

#define LAMP_STATE false

typedef struct{
    uint8_t m_x0;
    uint8_t m_y0;
    uint8_t m_x1;
    uint8_t m_y1;
    uint8_t m_index;
    uint8_t m_flags;
}Vector_t;

typedef struct
{
    uint8_t m_index;
    uint8_t m_reserved;
    int16_t m_angle;
} IntersectionLine_t;

typedef struct 
{
    uint8_t m_x;
    uint8_t m_y;
    uint8_t m_n;
    uint8_t m_reserved;

    IntersectionLine_t m_intLines[CAMERA_MAX_INT_LINES];
    
}Intersection_t;

typedef struct{
    uint8_t numVectors;
    Vector_t vectors[CAMERA_MAX_VECTORS];

    uint8_t numIntersections;
    Intersection_t intersections[CAMERA_MAX_INTERSECTIONS];
}CamFeature_t;


void Camera_Init(void);
// White illumination LEDs; call from the same task that reads camera features.
esp_err_t Camera_SetLamp(bool on);
// Last acknowledged state: -1 unknown, 0 off, 1 on. Read on the camera task.
int8_t Camera_GetLampState(void);
esp_err_t Camera_getMainFeatures(void); //Request and received features from Pixy2 
// Keep the primary tracking vector and refresh visible intersections with getAllFeatures.
esp_err_t Camera_getMainFeaturesWithIntersections(void);
void Camera_getFeatures(CamFeature_t *output); //Get feature
// Default intersection turn in degrees (-180..180): 0 straight, +90 left, -90 right.
esp_err_t Camera_setDefaultTurn(int16_t angle);
esp_err_t Camera_setNextTurn(int16_t angle); //Set the next turn to track when enter a intersection 

#endif /*CAMERA_INTERFACE_H*/
