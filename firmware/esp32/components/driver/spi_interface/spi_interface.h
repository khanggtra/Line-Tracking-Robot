#ifndef SPI_INTERFACE_H
#define SPI_INTERFACE_H

#include <stdint.h>
#define SPI_FRAME_SIZE 5

void SPI_Init(void);
void SPI_Transmit(void);
void SPI_setTXdata(uint8_t* transfer_data); //Set TX data to tranfer
void SPI_getRXdata(uint8_t* received_data); //Get RX data

#endif /*SPI_INTERFACE*/