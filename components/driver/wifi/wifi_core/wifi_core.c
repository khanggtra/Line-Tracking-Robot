
#include "wifi_core.h"
#include "board.h"

#include <stdbool.h>
#include <string.h>

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"

static const char *TAG = "WIFI_CORE";

static bool wifi_initialized = false;

esp_err_t WIFI_CoreInit(void)
{
    esp_err_t err;

    if (strcmp(WIFI_AP_PASSWORD, "SET_A_SECURE_PASSWORD") == 0)
    {
        ESP_LOGE(TAG, "Configure WIFI_AP_PASSWORD before starting the access point");
        return ESP_ERR_INVALID_STATE;
    }

    /* Initialize NVS */
    err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS initialization failed");
        return err;
    }

    /* Initialize TCP/IP stack */
    err = esp_netif_init();

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        return err;
    }

    /* Create default event loop */
    err = esp_event_loop_create_default();

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        return err;
    }

    /* Create Wi-Fi Access Point interface */
    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();

    if (ap_netif == NULL)
    {
        ESP_LOGE(TAG, "Failed to create AP interface");
        return ESP_FAIL;
    }

    /* Initialize Wi-Fi driver */
    wifi_init_config_t wifi_init_cfg = WIFI_INIT_CONFIG_DEFAULT();

    err = esp_wifi_init(&wifi_init_cfg);

    if (err != ESP_OK)
    {
        return err;
    }

    /* Configure Access Point */
    wifi_config_t ap_config = {0};

    memcpy(ap_config.ap.ssid,
           WIFI_AP_SSID,
           strlen(WIFI_AP_SSID));

    memcpy(ap_config.ap.password,
           WIFI_AP_PASSWORD,
           strlen(WIFI_AP_PASSWORD));

    ap_config.ap.ssid_len = strlen(WIFI_AP_SSID);
    ap_config.ap.channel = WIFI_AP_CHANNEL;
    ap_config.ap.max_connection = WIFI_AP_MAX_CONNECTIONS;
    ap_config.ap.authmode = WIFI_AUTH_WPA2_PSK;

    /* Set Wi-Fi mode */
    err = esp_wifi_set_mode(WIFI_MODE_AP);

    if (err != ESP_OK)
    {
        return err;
    }

    /* Apply Access Point configuration */
    err = esp_wifi_set_config(WIFI_IF_AP, &ap_config);

    if (err != ESP_OK)
    {
        return err;
    }

    /* Start Wi-Fi */
    err = esp_wifi_start();

    if (err != ESP_OK)
    {
        return err;
    }

    wifi_initialized = true;

    ESP_LOGI(TAG, "Wi-Fi Access Point started");
    ESP_LOGI(TAG, "SSID: %s", WIFI_AP_SSID);
    ESP_LOGI(TAG, "IP: %s", WIFI_AP_IP);

    return ESP_OK;
}

bool WIFI_CoreIsInitialized(void)
{
    return wifi_initialized;
}
