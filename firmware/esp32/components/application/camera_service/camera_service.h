#ifndef CAMERA_SERVICE_H
#define CAMERA_SERVICE_H

#include "camera_interface.h"

typedef struct {
    CamFeature_t main_features;
    CamFeature_t intersection_features;
    uint32_t frame_sequence;
    uint32_t intersection_sequence;
    int64_t frame_time_us;
    int64_t intersection_time_us;
    esp_err_t frame_status;
    esp_err_t intersection_status;
    int8_t lamp_state;
    bool ready;
} CameraServiceSnapshot_t;

// Initialize before creating either application task. Neither function waits for UART.
void CameraService_Init(void);
esp_err_t CameraService_Start(void);
void CameraService_GetSnapshot(CameraServiceSnapshot_t *output);
void CameraService_SetIntersectionTracking(bool enabled);
esp_err_t CameraService_RequestLamp(bool on);
esp_err_t CameraService_RequestDefaultTurn(int16_t angle);
esp_err_t CameraService_RequestNextTurn(int16_t angle, uint32_t *request_id);
// ESP_ERR_NOT_FINISHED until this request's ACK has been received.
esp_err_t CameraService_GetNextTurnResult(uint32_t request_id);
void CameraService_CancelNextTurn(uint32_t request_id);

// One worker iteration; only the camera task calls this in firmware.
void CameraService_Process(void);

#endif
