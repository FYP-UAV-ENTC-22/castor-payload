idf_component_register(SRCS "main.c" "zpub.c" "timesync.c" INCLUDE_DIRS "."
    PRIV_REQUIRES esp_wifi esp_netif nvs_flash esp_driver_uart esp_driver_usb_serial_jtag esp_timer lwip zenohpico)
