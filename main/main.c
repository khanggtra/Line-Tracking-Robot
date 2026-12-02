#include "app_task.h"

#include "esp_log.h"
#include "esp_ota_ops.h"

static const char *TAG = "MAIN";

static esp_err_t app_confirm_ota_image(void)
{
    const esp_partition_t *running_partition =
        esp_ota_get_running_partition();
    if (running_partition == NULL)
    {
        ESP_LOGE(TAG, "Cannot determine running partition");
        return ESP_FAIL;
    }

    esp_ota_img_states_t image_state;
    esp_err_t err = esp_ota_get_state_partition(
        running_partition,
        &image_state
    );
    if (err == ESP_ERR_NOT_FOUND)
    {
        return ESP_OK;
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Cannot read OTA image state: %s",
                 esp_err_to_name(err));
        return err;
    }

    if (image_state != ESP_OTA_IMG_PENDING_VERIFY)
    {
        return ESP_OK;
    }

    err = esp_ota_mark_app_valid_cancel_rollback();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Cannot confirm OTA image: %s",
                 esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "OTA image passed startup checks and is marked valid");
    return ESP_OK;
}

static void app_rollback_if_pending(void)
{
    const esp_partition_t *running_partition =
        esp_ota_get_running_partition();
    if (running_partition == NULL)
    {
        ESP_LOGE(TAG, "Cannot determine running partition for rollback");
        return;
    }

    esp_ota_img_states_t image_state;
    esp_err_t err = esp_ota_get_state_partition(
        running_partition,
        &image_state
    );
    if (err != ESP_OK)
    {
        if (err != ESP_ERR_NOT_FOUND)
        {
            ESP_LOGE(TAG, "Cannot read OTA image state for rollback: %s",
                     esp_err_to_name(err));
        }
        return;
    }

    if (image_state == ESP_OTA_IMG_PENDING_VERIFY)
    {
        ESP_LOGE(TAG, "Startup checks failed; rolling back OTA image");
        err = esp_ota_mark_app_invalid_rollback_and_reboot();
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "OTA rollback failed: %s", esp_err_to_name(err));
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Robot system starting...");

    esp_err_t err = app_task_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Application initialization failed: %s",
                 esp_err_to_name(err));
        app_rollback_if_pending();
        return;
    }

    err = app_confirm_ota_image();
    if (err != ESP_OK)
    {
        app_rollback_if_pending();
        return;
    }

}
