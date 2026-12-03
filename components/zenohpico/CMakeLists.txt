# zenoh-pico 1.10.1 (matches zenoh-bridge-ros2dds 1.10.1 on the Pis) as an ESP-IDF component.
# config.h is generated once on the host: zenoh-pico/gen (cmake -DZP_PLATFORM=espidf ...).
set(ZP ${CMAKE_CURRENT_LIST_DIR}/zenoh-pico)
file(GLOB_RECURSE ZP_ALL ${ZP}/src/*.c)
list(FILTER ZP_ALL EXCLUDE REGEX ".*/src/(system|link/transport)/.*")
set(ZP_SRCS ${ZP_ALL}
    ${ZP}/src/system/common/platform.c
    ${ZP}/src/system/espidf/system.c
    ${ZP}/src/system/socket/esp32.c
    ${ZP}/src/link/transport/common/address.c
    ${ZP}/src/link/transport/common/endpoints.c
    ${ZP}/src/link/transport/tcp/address.c
    ${ZP}/src/link/transport/tcp/tcp_esp32.c
    ${ZP}/src/link/transport/udp/address.c
    ${ZP}/src/link/transport/udp/udp_esp32.c
    ${ZP}/src/link/transport/udp/udp_multicast_esp32.c
    ${ZP}/src/link/transport/serial/uart_espidf.c
    ${ZP}/src/link/transport/upper/serial_protocol.c
    ${ZP}/src/link/transport/upper/tls_stream.c
    ${ZP}/src/link/transport/upper/ws_stream.c)
idf_component_register(SRCS ${ZP_SRCS}
    INCLUDE_DIRS ${ZP}/gen/include ${ZP}/include
    REQUIRES lwip esp_timer esp_driver_uart esp_netif freertos)
target_compile_definitions(${COMPONENT_LIB} PUBLIC ZENOH_ESPIDF Z_FEATURE_UNSTABLE_API)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error -Wno-stringop-truncation -Wno-error=stringop-truncation -Wno-error=all -Wno-error=maybe-uninitialized -Wno-maybe-uninitialized -Wno-unused-parameter -Wno-missing-field-initializers -Wno-sign-compare)
