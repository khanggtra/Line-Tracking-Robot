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
#define CAMERA_VECTOR_FLAG_INTERSECTION_PRESENT 0x04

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


// UART operations below belong exclusively to the camera service task.
esp_err_t Camera_Init(void);
esp_err_t Camera_SetLamp(bool on);
// Last acknowledged state: -1 unknown, 0 off, 1 on. Read on the camera task.
int8_t Camera_GetLampState(void);
// ESP_ERR_NOT_FINISHED means Pixy2 has no new frame; output is unchanged.
esp_err_t Camera_ReadMainFeatures(CamFeature_t *output);
esp_err_t Camera_ReadIntersections(CamFeature_t *output);
// Default intersection turn in degrees (-180..180): 0 straight, +90 left, -90 right.
esp_err_t Camera_setDefaultTurn(int16_t angle);
esp_err_t Camera_setNextTurn(int16_t angle); //Set the next turn to track when enter a intersection 

#endif /*CAMERA_INTERFACE_H*/
