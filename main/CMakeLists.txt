idf_component_register(SRCS "main.c" "zpub.c" "timesync.c" "lora_link.cpp" "mavfc.c" INCLUDE_DIRS "."
    PRIV_REQUIRES esp_wifi esp_netif nvs_flash esp_driver_uart esp_driver_usb_serial_jtag esp_timer lwip zenohpico jgromes__radiolib)

# timesync.c: the build machine's UTC offset, to turn __DATE__/__TIME__ (local) into UTC
execute_process(COMMAND date +%z OUTPUT_VARIABLE TZ_HHMM OUTPUT_STRIP_TRAILING_WHITESPACE)
string(SUBSTRING "${TZ_HHMM}" 0 1 TZ_SIGN)
string(SUBSTRING "${TZ_HHMM}" 1 2 TZ_H)
string(SUBSTRING "${TZ_HHMM}" 3 2 TZ_M)
math(EXPR TZ_S "${TZ_H} * 3600 + ${TZ_M} * 60")
if(TZ_SIGN STREQUAL "-")
  math(EXPR TZ_S "0 - ${TZ_S}")
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE BUILD_UTC_OFFSET_S=${TZ_S})
