#ifndef BOARD_H
#define BOARD_H

//SPI
#define PIN_SPI_MOSI 23
#define PIN_SPI_MISO 19
#define PIN_SPI_CLK 18
#define PIN_SPI_CS 5

#define SPI_HOST_USED SPI2_HOST

#define CLOCK_SPEED 1000000U

//UART
#define PIN_UART_TX 17
#define PIN_UART_RX 16
// Must match the UART baudrate configured in PixyMon.
#define UART_BAUDRATE 115200
#define UART_PORT UART_NUM_1

//Weight sensor
#define WS_PIN 34


//Sonasensor
#define PIN_TRIG 4
#define PIN_ECHO 0

//Wifi config
// Set to 1 to enable the AP, TCP commands, telemetry and OTA at startup.
#define APP_WIFI_ENABLED 1

/* Wi-Fi Access Point */
#define WIFI_AP_SSID            "ROBOT_ESP32"
#define WIFI_AP_PASSWORD        "robot123"
#define WIFI_AP_CHANNEL         1
#define WIFI_AP_MAX_CONNECTIONS 1

/* Network configuration */
#define WIFI_AP_IP              "192.168.4.1"
#define WIFI_AP_GATEWAY         "192.168.4.1"
#define WIFI_AP_NETMASK         "255.255.255.0"

/* TCP Server */
#define WIFI_TCP_PORT           5000
#define WIFI_TCP_RX_BUFFER_SIZE 512
#define WIFI_TCP_TX_BUFFER_SIZE 512

/* Telemetry */
#define WIFI_TELEMETRY_PERIOD_MS 100

#endif /*BOARD_H*/
