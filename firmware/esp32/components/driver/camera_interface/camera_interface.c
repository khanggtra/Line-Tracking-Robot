
#include "camera_interface.h"
#include "uart_interface.h"

#include "esp_timer.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

//Config

#define CAMERA_MAX_PAYLOAD_SIZE       255U
#define CAMERA_UART_TIMEOUT_MS        100U
#define CAMERA_BUSY_RETRY_DELAY_MS    10U
#define CAMERA_BOOT_TIMEOUT_MS        5000U
#define CAMERA_BOOT_RETRY_DELAY_MS    50U

#define PIXY_REQUEST_SYNC_1            0xAE
#define PIXY_REQUEST_SYNC_2            0xC1

#define PIXY_RESPONSE_SYNC_1           0xAF
#define PIXY_RESPONSE_SYNC_2           0xC1

#define PIXY_TYPE_GET_VERSION          0x0E
#define PIXY_TYPE_VERSION_RESPONSE     0x0F
#define PIXY_TYPE_SET_LAMP             0x16
#define PIXY_TYPE_GET_MAIN_FEATURES    0x30
#define PIXY_TYPE_LINE_RESPONSE        0x31
#define PIXY_TYPE_ERROR_RESPONSE       0x03
#define PIXY_RESULT_BUSY               (-2)

#define PIXY_GET_MAIN_FEATURES         0x00
#define PIXY_GET_ALL_FEATURES          0x01
#define PIXY_TRACKER_VALID             0x00
#define PIXY_TRACKER_TRAILING          0x01

#define PIXY_FEATURE_VECTOR            0x01
#define PIXY_FEATURE_INTERSECTION      0x02
#define PIXY_FEATURE_BARCODE           0x04

#define PIXY_FEATURE_SECTION_VECTOR       0x01
#define PIXY_FEATURE_SECTION_INTERSECTION 0x02
#define PIXY_FEATURE_SECTION_BARCODE      0x04

#define PIXY_VECTOR_SIZE               6U
#define PIXY_INTERSECTION_SIZE         28U
#define PIXY_BARCODE_SIZE              4U

#define PIXY_TYPE_SET_NEXT_TURN         0x3A
#define PIXY_TYPE_SET_DEFAULT_TURN      0x3C

static const char *TAG = "CAMERA";

typedef struct {
    uint8_t type;
    uint8_t length;
    uint16_t checksum;
    uint8_t payload[CAMERA_MAX_PAYLOAD_SIZE];
} CameraPacket_t; //packet from Pixy2

static CamFeature_t camera_features;
static bool camera_uart_ready;
//Send request message via UART
static esp_err_t sendRequest(uint8_t request_type, uint8_t features);
static esp_err_t requestFeatures(uint8_t request_type, uint8_t features,
                                 CamFeature_t *output, int64_t deadline_us);
static esp_err_t updateFeatures(uint8_t continuous_features);
//Re-read the message frome ring buffer until get enough data (length)
static esp_err_t readExactUntil(uint8_t *buffer, size_t length, int64_t deadline_us);
//Get packet from UART message
static esp_err_t readPacket(CameraPacket_t *packet, uint32_t timeout_ms);
static esp_err_t waitForCameraReady(void);
static esp_err_t setTurn(uint8_t request_type, int16_t angle, uint32_t timeout_ms);
static esp_err_t setLamp(bool upper, bool lower);

static uint16_t calculateChecksum(const uint8_t *data, size_t length);

static esp_err_t parseVectorSection(const uint8_t *data, size_t length, CamFeature_t *output);

static esp_err_t parseIntersectionSection(const uint8_t *data, size_t length, CamFeature_t *output);

static esp_err_t parseBarcodeSection(const uint8_t *data, size_t length, CamFeature_t *output);

static esp_err_t parseFeatures(const uint8_t *payload, size_t payload_length, CamFeature_t *output);

void Camera_Init(void){
    camera_uart_ready = false;
    memset(&camera_features, 0, sizeof(camera_features));
    esp_err_t err = UART_Init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART initialization failed: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "Waiting for Pixy2 startup (up to %u ms)",
             CAMERA_BOOT_TIMEOUT_MS);
    err = waitForCameraReady();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Pixy2 startup failed: %s",
                 esp_err_to_name(err));
        return;
    }

    camera_uart_ready = true;
    ESP_LOGI(TAG, "Pixy2 is ready");

    // err = setLamp(true, false);
    // if (err != ESP_OK) {
    //     ESP_LOGW(TAG, "Failed to turn on Pixy2 lamp: %s",
    //              esp_err_to_name(err));
    // } else {
    //     ESP_LOGI(TAG, "Pixy2 lamp is on");
    // }
}

static esp_err_t setLamp(bool upper, bool lower)
{
    const uint8_t request_packet[] = {
        PIXY_REQUEST_SYNC_1,
        PIXY_REQUEST_SYNC_2,
        PIXY_TYPE_SET_LAMP,
        0x02,                    // Payload length
        upper ? 1U : 0U,        // White illumination LEDs
        lower ? 1U : 0U         // Lower RGB LED
    };

    if (UART_Transmit(request_packet, sizeof(request_packet)) !=
        (int)sizeof(request_packet)) {
        return ESP_FAIL;
    }

    CameraPacket_t response;
    esp_err_t err = readPacket(&response, CAMERA_UART_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }
    if (response.type != 0x01U || response.length != 4U) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    const uint32_t result =
        (uint32_t)response.payload[0] |
        ((uint32_t)response.payload[1] << 8) |
        ((uint32_t)response.payload[2] << 16) |
        ((uint32_t)response.payload[3] << 24);

    return (int32_t)result < 0 ? ESP_FAIL : ESP_OK;
}

static esp_err_t waitForCameraReady(void)
{
    static const uint8_t version_request[] = {
        PIXY_REQUEST_SYNC_1, PIXY_REQUEST_SYNC_2, PIXY_TYPE_GET_VERSION, 0x00
    };
    const int64_t deadline_us =
        esp_timer_get_time() + (int64_t)CAMERA_BOOT_TIMEOUT_MS * 1000LL;
    bool version_received = false;

    while (esp_timer_get_time() < deadline_us) {
        const int64_t remaining_us = deadline_us - esp_timer_get_time();
        if (remaining_us <= 0) {
            break;
        }
        uint32_t timeout_ms = (uint32_t)((remaining_us + 999) / 1000);
        if (timeout_ms > CAMERA_UART_TIMEOUT_MS) {
            timeout_ms = CAMERA_UART_TIMEOUT_MS;
        }

        if (!version_received) {
            if (UART_Transmit(version_request, sizeof(version_request)) ==
                (int)sizeof(version_request)) {
                CameraPacket_t response;
                if (readPacket(&response, timeout_ms) == ESP_OK &&
                    response.type == PIXY_TYPE_VERSION_RESPONSE &&
                    response.length >= 6U) {
                    version_received = true;
                    continue;
                }
            }
        } else if (setTurn(PIXY_TYPE_SET_NEXT_TURN, 90, timeout_ms) == ESP_OK) {
            return ESP_OK;
        }

        // The line program may still be changing after the version responds.
        if (deadline_us - esp_timer_get_time() <=
            (int64_t)CAMERA_BOOT_RETRY_DELAY_MS * 1000LL) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(CAMERA_BOOT_RETRY_DELAY_MS));
    }

    return ESP_ERR_TIMEOUT;
}

esp_err_t Camera_getMainFeatures(void){
    return updateFeatures(0U);
}

esp_err_t Camera_getMainFeaturesWithBarcodes(void){
    return updateFeatures(PIXY_FEATURE_BARCODE);
}

esp_err_t Camera_getMainFeaturesWithIntersections(void){
    return updateFeatures(PIXY_FEATURE_INTERSECTION);
}

static esp_err_t updateFeatures(uint8_t continuous_features){
    if (!camera_uart_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    CamFeature_t new_features = {0};
    const int64_t deadline_us =
        esp_timer_get_time() + (int64_t)CAMERA_UART_TIMEOUT_MS * 1000LL;
    esp_err_t result = requestFeatures(
        PIXY_GET_MAIN_FEATURES,
        PIXY_FEATURE_VECTOR | PIXY_FEATURE_INTERSECTION | PIXY_FEATURE_BARCODE,
        &new_features, deadline_us);
    if (result != ESP_OK) {
        return result;
    }

    if (continuous_features != 0U) {
        // Main features report each barcode/intersection only once. All features
        // refresh visibility without replacing the primary tracking vector.
        CamFeature_t visible_features = {0};
        result = requestFeatures(PIXY_GET_ALL_FEATURES, continuous_features,
                                 &visible_features, deadline_us);
        if (result != ESP_OK) {
            return result;
        }

        if ((continuous_features & PIXY_FEATURE_BARCODE) != 0U) {
            new_features.numBarcodes = 0;
            for (uint8_t i = 0; i < visible_features.numBarcodes; i++) {
                const Barcode_t *barcode = &visible_features.barcodes[i];
                // getAllFeatures also includes trackers still awaiting validation.
                if (barcode->m_flags != PIXY_TRACKER_VALID &&
                    barcode->m_flags != PIXY_TRACKER_TRAILING) {
                    continue;
                }
                new_features.barcodes[new_features.numBarcodes++] = *barcode;
            }
        }
        if ((continuous_features & PIXY_FEATURE_INTERSECTION) != 0U) {
            new_features.numIntersections = visible_features.numIntersections;
            memcpy(new_features.intersections, visible_features.intersections,
                   sizeof(new_features.intersections));
        }
    }

    // Both requests share one deadline; publish only a complete, valid sample.
    camera_features = new_features;
    return ESP_OK;
}

static esp_err_t requestFeatures(uint8_t request_type, uint8_t features,
                                 CamFeature_t *output, int64_t deadline_us){
    CameraPacket_t packet;
    esp_err_t result;

    while (1) {
        if (esp_timer_get_time() >= deadline_us) {
            return ESP_ERR_TIMEOUT;
        }

        result = sendRequest(request_type, features);
        if (result != ESP_OK) {
            ESP_LOGW(TAG, "Failed to send feature request: %s",
                     esp_err_to_name(result));
            return result;
        }
        //Calcute time remain until deadline
        int64_t remaining_us = deadline_us - esp_timer_get_time();
        if (remaining_us <= 0) {
            return ESP_ERR_TIMEOUT;
        }

        result = readPacket( //Wait and read the message from Pixy2 and translate it to packet
            &packet,
            (uint32_t)((remaining_us + 999) / 1000)
        );

        if (result != ESP_OK) {
            ESP_LOGW(TAG, "Pixy2 feature response failed: %s",
                     esp_err_to_name(result));
            return result;
        }

        if ((packet.type == PIXY_TYPE_ERROR_RESPONSE) &&
            (packet.length == 1U) &&
            ((int8_t)packet.payload[0] == PIXY_RESULT_BUSY)) {
            if ((deadline_us - esp_timer_get_time()) <=
                (int64_t)CAMERA_BUSY_RETRY_DELAY_MS * 1000LL) {
                return ESP_ERR_TIMEOUT;
            }

            // Wait for a new frame, then resend within the original timeout.
            vTaskDelay(pdMS_TO_TICKS(CAMERA_BUSY_RETRY_DELAY_MS));
            continue;
        }

        break;
    }

    if (packet.type != PIXY_TYPE_LINE_RESPONSE) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    return parseFeatures(
        packet.payload,
        packet.length,
        output
    );
}

void Camera_getFeatures(CamFeature_t *output){
    if (output == NULL) {
        return;
    }

    *output = camera_features;
}

esp_err_t Camera_setDefaultTurn(int16_t angle)
{
    if (!camera_uart_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    if (angle < -180 || angle > 180) {
        return ESP_ERR_INVALID_ARG;
    }

    return setTurn(PIXY_TYPE_SET_DEFAULT_TURN, angle, CAMERA_UART_TIMEOUT_MS);
}

//Set the next turn to track when enter a intersection 
esp_err_t Camera_setNextTurn(int16_t angle)
{
    if (!camera_uart_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    return setTurn(PIXY_TYPE_SET_NEXT_TURN, angle, CAMERA_UART_TIMEOUT_MS);
}

static esp_err_t setTurn(uint8_t request_type, int16_t angle, uint32_t timeout_ms)
{
    uint16_t angle_raw = (uint16_t)angle;

    const uint8_t request_packet[] = {
        PIXY_REQUEST_SYNC_1,
        PIXY_REQUEST_SYNC_2,
        request_type,
        0x02,                               // Payload length
        (uint8_t)(angle_raw & 0xFF),        // Lower byte
        (uint8_t)((angle_raw >> 8) & 0xFF)  // Higher byte
    };

    if (UART_Transmit(request_packet, sizeof(request_packet)) !=
        (int)sizeof(request_packet)) {
        return ESP_FAIL;
    }

    // Wait for the ACK response.
    CameraPacket_t response;

    esp_err_t result = readPacket(
        &response,
        timeout_ms
    );

    if (result != ESP_OK) {
        return result;
    }

    // Check ACK packet type and payload length.
    if ((response.type != 0x01U) || (response.length != 4U)) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    const uint32_t camera_result =
        (uint32_t)response.payload[0] |
        ((uint32_t)response.payload[1] << 8) |
        ((uint32_t)response.payload[2] << 16) |
        ((uint32_t)response.payload[3] << 24);

    return (int32_t)camera_result < 0 ? ESP_FAIL : ESP_OK;
}

//Request transmission

static esp_err_t sendRequest(uint8_t request_type, uint8_t features){
    const uint8_t request_packet[] = {
        PIXY_REQUEST_SYNC_1,
        PIXY_REQUEST_SYNC_2,
        PIXY_TYPE_GET_MAIN_FEATURES,
        0x02,   //Length of payload
        request_type,
        features
    };

    return UART_Transmit(request_packet, sizeof(request_packet)) ==
        (int)sizeof(request_packet) ? ESP_OK : ESP_FAIL;
}

//Re-read the message frome ring buffer until get enough data (length)
static esp_err_t readExactUntil(uint8_t *buffer, size_t length, int64_t deadline_us){
    if (buffer == NULL && length > 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t total_received = 0U;

    while (total_received < length) {

        int64_t remaining_us =
            deadline_us - esp_timer_get_time();

        if (remaining_us <= 0) {
            return ESP_ERR_TIMEOUT;
        }

        /*
         * UART_Receive() accepts timeout in milliseconds.
         * Round up the remaining time to milliseconds.
         */
        uint32_t timeout_ms =
            (uint32_t)((remaining_us + 999) / 1000);

        int received = UART_Receive(
            &buffer[total_received],
            length - total_received,
            timeout_ms
        );

        if (received < 0) {
            return ESP_FAIL;
        }

        if (received == 0) {
            return ESP_ERR_TIMEOUT;
        }

        if ((size_t)received > (length - total_received)) {
            return ESP_FAIL;
        }

        total_received += (size_t)received;
    }

    return ESP_OK;
}


static esp_err_t readPacket(CameraPacket_t *packet, uint32_t timeout_ms)
{
    if (packet == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const int64_t deadline_us =
        esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;

    uint8_t byte;
    uint8_t previous_byte = 0U;

    // Find response synchronization bytes: AF C1.
    while (1) {
        esp_err_t result = readExactUntil(
            &byte,
            1U,
            deadline_us
        );

        if (result != ESP_OK) {
            return result;
        }

        if ((previous_byte == PIXY_RESPONSE_SYNC_1) &&
            (byte == PIXY_RESPONSE_SYNC_2)) {
            break;
        }

        previous_byte = byte;
    }

    // Read packet header: Type + Length.
    uint8_t header[2];

    esp_err_t result = readExactUntil(
        header,
        sizeof(header),
        deadline_us
    );

    if (result != ESP_OK) {
        return result;
    }

    packet->type = header[0];
    packet->length = header[1];

    // Read 16-bit checksum, little-endian.
    uint8_t checksum_bytes[2];

    result = readExactUntil(
        checksum_bytes,
        sizeof(checksum_bytes),
        deadline_us
    );

    if (result != ESP_OK) {
        return result;
    }

    packet->checksum =
        (uint16_t)checksum_bytes[0] |
        ((uint16_t)checksum_bytes[1] << 8);

    // Read complete payload.
    if (packet->length > 0U) {
        result = readExactUntil(
            packet->payload,
            packet->length,
            deadline_us
        );

        if (result != ESP_OK) {
            return result;
        }
    }

    // Verify packet checksum.
    uint16_t calculated_checksum = calculateChecksum(
        packet->payload,
        packet->length
    );

    if (calculated_checksum != packet->checksum) {
        return ESP_ERR_INVALID_CRC;
    }

    return ESP_OK;
}



static uint16_t calculateChecksum(const uint8_t *data, size_t length){
    uint16_t checksum = 0U;

    for (size_t i = 0U; i < length; i++) {
        checksum += data[i];
    }

    return checksum;
}
//Get vector from packet if data type is Vector
static esp_err_t parseVectorSection(const uint8_t *data, size_t length, CamFeature_t *output){
    if (data == NULL || output == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if ((length % PIXY_VECTOR_SIZE) != 0U) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t vector_count = length / PIXY_VECTOR_SIZE;

    if (vector_count > CAMERA_MAX_VECTORS) {
        return ESP_ERR_INVALID_SIZE;
    }

    for (size_t i = 0U; i < vector_count; i++) {

        const size_t offset = i * PIXY_VECTOR_SIZE;

        Vector_t *vector = &output->vectors[i];

        vector->m_x0    = data[offset + 0U];
        vector->m_y0    = data[offset + 1U];
        vector->m_x1    = data[offset + 2U];
        vector->m_y1    = data[offset + 3U];
        vector->m_index = data[offset + 4U];
        vector->m_flags = data[offset + 5U];
    }

    output->numVectors = (uint8_t)vector_count;

    return ESP_OK;
}
//Get intersection from packet if its data type is Intersection
static esp_err_t parseIntersectionSection(const uint8_t *data, size_t length, CamFeature_t *output){
    if (data == NULL || output == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t offset = 0U;
    size_t intersection_count = 0U;
    Intersection_t ignored_intersection;

    while (offset < length) {

        // Each intersection includes a 4-byte header and six 4-byte line slots.
        if ((length - offset) < PIXY_INTERSECTION_SIZE) {
            return ESP_ERR_INVALID_SIZE;
        }

        Intersection_t *intersection =
            intersection_count < CAMERA_MAX_INTERSECTIONS
                ? &output->intersections[intersection_count]
                : &ignored_intersection;

        intersection->m_x = data[offset++];
        intersection->m_y = data[offset++];
        intersection->m_n = data[offset++];
        intersection->m_reserved = data[offset++];

        if (intersection->m_n > CAMERA_MAX_INT_LINES) {
            return ESP_ERR_INVALID_SIZE;
        }

        // Each intersection line contains 4 bytes.
        size_t branch_data_size =
            (size_t)intersection->m_n * 4U;

        if (branch_data_size > (PIXY_INTERSECTION_SIZE - 4U)) {
            return ESP_ERR_INVALID_SIZE;
        }

        for (size_t i = 0U; i < intersection->m_n; i++) {

            intersection->m_intLines[i].m_index =
                data[offset];

            intersection->m_intLines[i].m_reserved =
                data[offset + 1U];

            uint16_t angle_raw =
                (uint16_t)data[offset + 2U] |
                ((uint16_t)data[offset + 3U] << 8);

            intersection->m_intLines[i].m_angle =
                (int16_t)angle_raw;

            offset += 4U;
        }

        // Skip unused line slots in the fixed-size intersection record.
        offset += PIXY_INTERSECTION_SIZE - 4U - branch_data_size;

        intersection_count++;
    }

    output->numIntersections =
        (uint8_t)(intersection_count < CAMERA_MAX_INTERSECTIONS
                      ? intersection_count : CAMERA_MAX_INTERSECTIONS);

    return ESP_OK;
}

static esp_err_t parseBarcodeSection(const uint8_t *data, size_t length, CamFeature_t *output)
{
    if (data == NULL || output == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if ((length % PIXY_BARCODE_SIZE) != 0U) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t barcode_count = length / PIXY_BARCODE_SIZE;

    if (barcode_count > CAMERA_MAX_BARCODES) {
        return ESP_ERR_INVALID_SIZE;
    }

    for (size_t i = 0U; i < barcode_count; i++) {
        size_t offset = i * PIXY_BARCODE_SIZE;
        Barcode_t *barcode = &output->barcodes[i];

        barcode->m_x = data[offset + 0U];
        barcode->m_y = data[offset + 1U];
        barcode->m_flags = data[offset + 2U];
        barcode->m_code = data[offset + 3U];
    }

    output->numBarcodes = (uint8_t)barcode_count;
    return ESP_OK;
}

static esp_err_t parseFeatures(const uint8_t *payload, size_t payload_length, CamFeature_t *output){
    if ((payload == NULL && payload_length > 0U) ||
        output == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t offset = 0U;

    while (offset < payload_length) {

        // Each Feature Section has Type + Length + Data.
        if ((payload_length - offset) < 2U) {
            return ESP_ERR_INVALID_SIZE;
        }

        uint8_t feature_type = payload[offset++];
        uint8_t feature_length = payload[offset++];

        if ((payload_length - offset) < feature_length) {
            return ESP_ERR_INVALID_SIZE;
        }

        esp_err_t result = ESP_OK;

        switch (feature_type) {

            case PIXY_FEATURE_SECTION_VECTOR:
                //Read Vector data
                result = parseVectorSection(
                    &payload[offset],
                    feature_length,
                    output
                );
                break;

            case PIXY_FEATURE_SECTION_INTERSECTION:
                //Read Intersection data
                result = parseIntersectionSection(
                    &payload[offset],
                    feature_length,
                    output
                );
                break;
            case PIXY_FEATURE_SECTION_BARCODE:
                result = parseBarcodeSection(
                    &payload[offset],
                    feature_length,
                    output
                );
                break;
            default:
                //Ignore unsupported feature sections.
                break;
        }

        if (result != ESP_OK) {
            return result;
        }

        offset += feature_length;
    }

    return ESP_OK;
}
