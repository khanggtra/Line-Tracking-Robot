
#include "wifi_ota.h"

#include <string.h>
#include <stdlib.h>

#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define WIFI_OTA_PORT          80
#define WIFI_OTA_BUFFER_SIZE   4096
#define WIFI_OTA_URI           "/update"

static httpd_handle_t s_http_server = NULL;
static volatile bool s_ota_in_progress = false;
static volatile wifi_ota_state_t s_ota_state =
    WIFI_OTA_STATE_IDLE;

/**
 * @brief Receive and write firmware image.
 */
static esp_err_t wifi_ota_update_handler(httpd_req_t *req)
{
    esp_err_t err = ESP_FAIL;
    esp_ota_handle_t ota_handle = 0;
    bool ota_started = false;

    char *buffer = NULL;

    const esp_partition_t *update_partition = NULL;

    size_t remaining = req->content_len;

    if (s_ota_in_progress)
    {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_send(req, "OTA is already running", HTTPD_RESP_USE_STRLEN);

        return ESP_OK;
    }

    s_ota_in_progress = true;
    s_ota_state = WIFI_OTA_STATE_RECEIVING;

    /*
     * Reject empty or oversized firmware.
     */
    if (req->content_len == 0)
    {
        err = ESP_ERR_INVALID_SIZE;
        goto ota_error;
    }

    /*
     * Select the next available OTA partition.
     */
    update_partition =
        esp_ota_get_next_update_partition(NULL);

    if (update_partition == NULL)
    {
        err = ESP_FAIL;
        goto ota_error;
    }

    /*
     * Check firmware size against partition capacity.
     */
    if (req->content_len > update_partition->size)
    {
        err = ESP_ERR_INVALID_SIZE;
        goto ota_error;
    }

    /*
     * Allocate receive buffer.
     */
    buffer = (char *)malloc(WIFI_OTA_BUFFER_SIZE);

    if (buffer == NULL)
    {
        err = ESP_ERR_NO_MEM;
        goto ota_error;
    }

    /*
     * Begin OTA using the exact HTTP content length.
     */
    err = esp_ota_begin(
        update_partition,
        req->content_len,
        &ota_handle
    );

    if (err != ESP_OK)
    {
        goto ota_error;
    }

    ota_started = true;

    /*
     * Receive firmware in blocks and write to Flash.
     */
    while (remaining > 0)
    {
        size_t chunk_size = remaining;

        if (chunk_size > WIFI_OTA_BUFFER_SIZE)
        {
            chunk_size = WIFI_OTA_BUFFER_SIZE;
        }

        int received = httpd_req_recv(
            req,
            buffer,
            chunk_size
        );

        if (received <= 0)
        {
            err = ESP_FAIL;
            goto ota_error;
        }

        err = esp_ota_write(
            ota_handle,
            buffer,
            (size_t)received
        );

        if (err != ESP_OK)
        {
            goto ota_error;
        }

        remaining -= (size_t)received;
    }

    free(buffer);
    buffer = NULL;

    /*
     * Validate the received firmware image.
     */
    s_ota_state = WIFI_OTA_STATE_VALIDATING;

    err = esp_ota_end(ota_handle);
    ota_started = false;

    if (err != ESP_OK)
    {
        goto ota_error;
    }

    /*
     * Set the new boot partition.
     */
    err = esp_ota_set_boot_partition(update_partition);

    if (err != ESP_OK)
    {
        goto ota_error;
    }

    s_ota_state = WIFI_OTA_STATE_SUCCESS;

    /*
     * Send HTTP response before restarting.
     */
    httpd_resp_set_type(req, "text/plain");

    err = httpd_resp_send(
        req,
        "OTA_SUCCESS",
        HTTPD_RESP_USE_STRLEN
    );

    /*
     * Do not restart if the HTTP response could not be sent.
     * The new boot partition has already been selected.
     */
    if (err != ESP_OK)
    {
        s_ota_in_progress = false;
        return ESP_OK;
    }

    vTaskDelay(pdMS_TO_TICKS(500));

    esp_restart();

    return ESP_OK;

ota_error:

    if (buffer != NULL)
    {
        free(buffer);
        buffer = NULL;
    }

    if (ota_started)
    {
        esp_ota_abort(ota_handle);
    }

    s_ota_state = WIFI_OTA_STATE_FAILED;
    s_ota_in_progress = false;

    httpd_resp_set_status(req, "500 Internal Server Error");
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_send(
        req,
        "OTA_FAILED",
        HTTPD_RESP_USE_STRLEN
    );

    return ESP_OK;
}

/**
 * @brief Initialize HTTP OTA server.
 */
esp_err_t WIFI_OTA_Init(void)
{
    if (s_http_server != NULL)
    {
        return ESP_OK;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    config.server_port = WIFI_OTA_PORT;

    esp_err_t err = httpd_start(
        &s_http_server,
        &config
    );

    if (err != ESP_OK)
    {
        s_http_server = NULL;
        return err;
    }

    httpd_uri_t ota_uri = {
        .uri = WIFI_OTA_URI,
        .method = HTTP_POST,
        .handler = wifi_ota_update_handler,
        .user_ctx = NULL
    };

    err = httpd_register_uri_handler(
        s_http_server,
        &ota_uri
    );

    if (err != ESP_OK)
    {
        httpd_stop(s_http_server);
        s_http_server = NULL;

        return err;
    }

    s_ota_state = WIFI_OTA_STATE_IDLE;

    return ESP_OK;
}

/**
 * @brief Stop HTTP OTA server.
 */
esp_err_t WIFI_OTA_Deinit(void)
{
    if (s_http_server == NULL)
    {
        return ESP_OK;
    }

    if (s_ota_in_progress)
    {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = httpd_stop(s_http_server);

    if (err == ESP_OK)
    {
        s_http_server = NULL;
    }

    return err;
}

/**
 * @brief Check OTA activity.
 */
bool WIFI_OTA_IsInProgress(void)
{
    return s_ota_in_progress;
}

/**
 * @brief Get OTA state.
 */
wifi_ota_state_t WIFI_OTA_GetState(void)
{
    return s_ota_state;
}
