#include "SPI_interface.h"
#include <string.h>

extern SPI_HandleTypeDef hspi1; // Declare the SPI handle for SPI1

static uint8_t spiTxBuffer[SPI_FRAME_SIZE]; // Transmit buffer for SPI data
static uint8_t spiRxBuffer[SPI_FRAME_SIZE]; // Receive buffer for SPI data

//Application data buffers
static uint8_t latestTxData[SPI_FRAME_SIZE];
static uint8_t receivedData[SPI_FRAME_SIZE];

static volatile uint8_t spi_transfer_complete = 0; // Flag to indicate if a transfer is complete
static volatile uint8_t spi_transfer_in_progress = 0; // Flag to indicate if a transfer is in progress
static volatile uint8_t spi_transfer_error = 0; // Flag to indicate if a transfer error occurred

void SPIInterface_Init(void) {
    // Initialize the SPI interface
    memset(spiTxBuffer, 0, sizeof(spiTxBuffer));
    memset(spiRxBuffer, 0, sizeof(spiRxBuffer));
    memset(latestTxData, 0, sizeof(latestTxData));
    memset(receivedData, 0, sizeof(receivedData));

    spi_transfer_complete = 0; // Reset the transfer complete flag
    spi_transfer_in_progress = 0; // Reset the transfer in progress flag
    spi_transfer_error = 0; // Reset the transfer error flag

    SPIInterface_Process();

}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
    
    if (hspi->Instance == SPI1){
        spi_transfer_error = 1; // Set the transfer error flag
        spi_transfer_in_progress = 0; // Reset the transfer in progress flag
        spi_transfer_complete = 0; // Reset the transfer complete flag
    }
}
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1){
        spi_transfer_complete = 1; // Set the transfer complete flag
        spi_transfer_in_progress = 0; // Reset the transfer in progress flag
    }
}

void SPIInterface_Process(void) {
    uint32_t primask;
    HAL_StatusTypeDef status;

    // Process received data from the completed transaction
    if (spi_transfer_complete != 0U)
    {
        primask = __get_PRIMASK();
        __disable_irq();

        if (spi_transfer_complete != 0U)
        {
            memcpy(receivedData, spiRxBuffer, SPI_FRAME_SIZE);
            spi_transfer_complete = 0U;
        }

        if (primask == 0U)
        {
            __enable_irq();
        }
    }

    // Do not start a new transaction if SPI is busy or has an error
    if ((spi_transfer_in_progress != 0U) ||
        (spi_transfer_error != 0U))
    {
        return;
    }

    /*
     * Snapshot the latest application data.
     * spiTxBuffer must remain unchanged during the SPI transaction.
     */
    primask = __get_PRIMASK();
    __disable_irq();

    memcpy(spiTxBuffer, latestTxData, SPI_FRAME_SIZE);
    spi_transfer_in_progress = 1U;

    if (primask == 0U)
    {
        __enable_irq();
    }

    // Arm the next SPI slave transaction
    status = HAL_SPI_TransmitReceive_IT(&hspi1, spiTxBuffer, spiRxBuffer, SPI_FRAME_SIZE);

    if (status != HAL_OK)
    {
        primask = __get_PRIMASK();
        __disable_irq();

        spi_transfer_error = 1U;
        spi_transfer_in_progress = 0U;
        spi_transfer_complete = 0U;

        if (primask == 0U)
        {
            __enable_irq();
        }

        Error_Handler();
    }
}

void SPIInterface_getRXdata(uint8_t *RX_data){
    uint32_t primask;

    if (RX_data == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    memcpy(RX_data, receivedData, SPI_FRAME_SIZE);

    if (primask == 0U)
    {
        __enable_irq();
    }
}

void SPIInterface_setTXdata(uint8_t *TX_data){
    uint32_t primask;

    if (TX_data == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    memcpy(latestTxData, TX_data, SPI_FRAME_SIZE);

    if (primask == 0U)
    {
        __enable_irq();
    }

}

