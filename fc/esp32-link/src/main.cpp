/*
 * XIAO ESP32-S3 MAVLink bridge with inline diagnostics.
 *
 *   T3 -> D7 / GPIO44 (UART0 RX)
 *   R3 <- D6 / GPIO43 (UART0 TX)
 *
 * A [STATS] line is emitted to USB every 2s. MAVLink parsers resync on
 * the 0xFD magic byte and skip anything else, so this text does not
 * break a host MAVLink client reading the same stream.
 */
#include <Arduino.h>

static const uint32_t FC_BAUD = 57600;

static uint32_t usb_rx = 0;    // bytes host -> ESP32 over USB
static uint32_t uart_tx = 0;   // bytes ESP32 -> FC on GPIO43
static uint32_t uart_rx = 0;   // bytes FC -> ESP32 on GPIO44
static uint32_t last_stats = 0;

void setup()
{
    Serial.begin(115200);
    Serial0.begin(FC_BAUD);
}

void loop()
{
    uint8_t buf[256];
    int n;

    n = Serial0.available();
    if (n > 0) {
        if (n > (int)sizeof(buf)) n = sizeof(buf);
        n = Serial0.readBytes(buf, n);
        if (n > 0) { Serial.write(buf, n); uart_rx += n; }
    }

    n = Serial.available();
    if (n > 0) {
        if (n > (int)sizeof(buf)) n = sizeof(buf);
        n = Serial.readBytes(buf, n);
        if (n > 0) {
            usb_rx += n;
            size_t w = Serial0.write(buf, n);
            Serial0.flush();
            uart_tx += w;
        }
    }

    uint32_t now = millis();
    if (now - last_stats > 2000) {
        last_stats = now;
        Serial.printf("\n[STATS] usb_rx=%lu uart_tx=%lu uart_rx=%lu\n",
                      (unsigned long)usb_rx, (unsigned long)uart_tx,
                      (unsigned long)uart_rx);
    }
}
