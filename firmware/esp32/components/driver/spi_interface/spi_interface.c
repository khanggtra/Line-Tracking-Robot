#include "spi_interface.h"
#include "driver/spi_master.h"
#include "board.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "SPI_LINK";
static spi_device_handle_t spi_device; //Declare device (Slave)

static uint8_t tx_data[SPI_FRAME_SIZE];
static uint8_t rx_data[SPI_FRAME_SIZE];

esp_err_t SPI_Init(void){
    if (spi_device != NULL) {
        return ESP_OK;
    }
    spi_bus_config_t bus_config = { //Config SPI bus
        .mosi_io_num = PIN_SPI_MOSI,
        .miso_io_num = PIN_SPI_MISO,
        .sclk_io_num = PIN_SPI_CLK,

        .quadhd_io_num = -1,
        .quadwp_io_num = -1,

        .max_transfer_sz = SPI_FRAME_SIZE //Size of tranfer data 16bit speed reference|| 16bit angle reference
    };
    esp_err_t err = spi_bus_initialize(
        SPI_HOST_USED,
        &bus_config,
        SPI_DMA_DISABLED
    );
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus initialization failed: %s", esp_err_to_name(err));
        return err;
    }

    spi_device_interface_config_t device_config = {
        .clock_speed_hz = CLOCK_SPEED,   //Select SPI clock speed
        .mode = 0, //SPI mode Low, 1 Edge
        .spics_io_num = PIN_SPI_CS, //SPI SC pin
        .queue_size = 1
    };

    //Register the device
    err = spi_bus_add_device(
        SPI_HOST_USED,
        &device_config,
        &spi_device
    );
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI device registration failed: %s", esp_err_to_name(err));
        spi_bus_free(SPI_HOST_USED);
        return err;
    }

    ESP_LOGI(TAG, "SPI ready: MOSI=%d MISO=%d SCK=%d CS=%d clock=%u Hz frame=%u bytes",
             PIN_SPI_MOSI, PIN_SPI_MISO, PIN_SPI_CLK, PIN_SPI_CS,
             (unsigned int)CLOCK_SPEED, (unsigned int)SPI_FRAME_SIZE);
    return ESP_OK;
}


esp_err_t SPI_Transmit(void) {
    if (spi_device == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    static spi_transaction_t transaction = {
        .length = 8*SPI_FRAME_SIZE, //Num of bit that have to transfer
        .tx_buffer = tx_data,
        .rx_buffer = rx_data
    };
    return spi_device_transmit(spi_device, &transaction);
}

void SPI_setTXdata(uint8_t *transfer_data){
    memcpy(tx_data, transfer_data, sizeof(tx_data));
}

void SPI_getRXdata(uint8_t *received_data){
    if (received_data == NULL){
        return;
    }
    memcpy(received_data, rx_data, sizeof(rx_data));
}
