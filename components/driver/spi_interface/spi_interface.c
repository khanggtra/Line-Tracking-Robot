#include "spi_interface.h"
#include "driver/spi_master.h"
#include "board.h"
#include <string.h>

static spi_device_handle_t spi_device; //Declare device (Slave)

static uint8_t tx_data[SPI_FRAME_SIZE];
static uint8_t rx_data[SPI_FRAME_SIZE];

void SPI_Init(void){
    spi_bus_config_t bus_config = { //Config SPI bus
        .mosi_io_num = PIN_SPI_MOSI,
        .miso_io_num = PIN_SPI_MISO,
        .sclk_io_num = PIN_SPI_CLK,

        .quadhd_io_num = -1,
        .quadwp_io_num = -1,

        .max_transfer_sz = SPI_FRAME_SIZE //Size of tranfer data 16bit speed reference|| 16bit angle reference
    };
    spi_bus_initialize(
        SPI_HOST_USED,
        &bus_config,
        SPI_DMA_DISABLED
    );

    spi_device_interface_config_t device_config = {
        .clock_speed_hz = CLOCK_SPEED,   //Select SPI clock speed
        .mode = 0, //SPI mode Low, 1 Edge
        .spics_io_num = PIN_SPI_CS, //SPI SC pin
        .queue_size = 1
    };

    //Register the device
    spi_bus_add_device(
        SPI_HOST_USED,
        &device_config,
        &spi_device
    );
}


void SPI_Transmit(void) {
    static spi_transaction_t transaction = {
        .length = 8*SPI_FRAME_SIZE, //Num of bit that have to transfer
        .tx_buffer = tx_data,
        .rx_buffer = rx_data
    };
    spi_device_transmit(spi_device, &transaction);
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