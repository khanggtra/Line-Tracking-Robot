
idf_component_register(
    SRCS
        "spi_interface/spi_interface.c"
        "uart_interface/uart_interface.c"
        "slaveunit_interface/slaveunit_interface.c"
        "camera_interface/camera_interface.c"
        "wifi/wifi_interface/wifi_interface.c"
        "wifi/wifi_core/wifi_core.c"
        "wifi/wifi_tcp/wifi_tcp.c"
        "wifi/wifi_ota/wifi_ota.c"

    INCLUDE_DIRS
        "."
        "spi_interface"
        "uart_interface"
        "slaveunit_interface"
        "camera_interface"
        "wifi/wifi_core"
        "wifi/wifi_tcp"
        "wifi/wifi_interface"
        "wifi/wifi_ota"

    REQUIRES
        esp_driver_spi
        esp_driver_uart
        esp_timer
        bsp
        esp_wifi
        esp_event
        esp_netif
        nvs_flash
        lwip
        app_update
        esp_http_server
)
