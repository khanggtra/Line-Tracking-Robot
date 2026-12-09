#include "spi_interface.h"
#include "driver/spi_master.h"
#include "board.h"

#include <stddef.h>

static spi_device_handle_t spi_device;

esp_err_t SPI_Init(void)
{
    if (spi_device != NULL) {
        return ESP_OK;
    }
    const spi_bus_config_t bus_config = {
        .mosi_io_num = PIN_SPI_MOSI,
        .miso_io_num = PIN_SPI_MISO,
        .sclk_io_num = PIN_SPI_CLK,
        .quadhd_io_num = -1,
        .quadwp_io_num = -1,
        .max_transfer_sz = SPI_FRAME_SIZE
    };
    esp_err_t err = spi_bus_initialize(SPI_HOST_USED, &bus_config, SPI_DMA_DISABLED);
    if (err != ESP_OK) {
        return err;
    }
    const spi_device_interface_config_t device_config = {
        .clock_speed_hz = CLOCK_SPEED,
        .mode = 0,
        .spics_io_num = PIN_SPI_CS,
        .queue_size = 1
    };
    err = spi_bus_add_device(SPI_HOST_USED, &device_config, &spi_device);
    if (err != ESP_OK) {
        spi_bus_free(SPI_HOST_USED);
    }
    return err;
}

esp_err_t SPI_Transfer(const uint8_t *tx, uint8_t *rx)
{
    if (tx == NULL || rx == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (spi_device == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    spi_transaction_t transaction = {
        .length = 8 * SPI_FRAME_SIZE,
        .tx_buffer = tx,
        .rx_buffer = rx
    };
    return spi_device_transmit(spi_device, &transaction);
}
