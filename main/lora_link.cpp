// LoRa link to the ground station: once a second, the status of every drone's pose link and RAPTOR state;
// in between it listens for the app's RAPTOR switches.
//
// Radio (must match the ground receiver): 866.0 MHz, SF7, BW 125 kHz, CR 4/5, sync word 0x12,
// preamble 8, CRC on. Wio-SX1262: TCXO 1.8 V on DIO3, DIO2 = RF switch, RXEN high while receiving.
// Both kit versions are tried (B2B connector, pin header).
//
// Status frame v2 (payload -> ground), little endian (the app's swarmgcs/lora.py decodes it):
//   0  u8  0xCA            magic
//   1  u8  2               version (v1 had no bytes 6-8 and 12 bytes per drone)
//   2  u16 seq
//   4  u8  flags           bit0 poses going out (last 0.5 s), bit1 ESP time is real (laptop/GPS),
//                          bit2 flight controller heard, bit3 test pose instead of the FC,
//                          bit4 stream switched on, bit5 FC armed, bit6 ESP time from GPS
//   5  u8  n               drones that follow
//   6  u8  RAPTOR switches the ESP is passing on to the drones (bit 0 = drone 1)
//   7  u8  bit0 the app's switch frames are fresh (heard in the last 3 s; else nothing is passed on)
//   8  u8  sequence number of the last switch frame heard
//   9  n x 16 bytes:
//      0 u8  drone number  (digits of its name: drone2 -> 2)
//      1 u8  flags         bit0 on castor-wifi, bit1 stream session open, bit2 link report fresh,
//                          bit3 delay figures valid, bit4 RAPTOR report fresh,
//                          bit5 the drone's clock is behind the ESP's (its delays came out
//                          negative: sent as none; usually for a minute after the ESP's
//                          clock stepped)
//      2 i8  Wi-Fi RSSI of the drone at the ESP [dBm], 0 if not on castor-wifi
//      3 u8  poses received in the last second (from the drone's report)
//      4 u16 delay median [0.1 ms]   (this second's poses, 0xFFFF = none)
//      6 u16 delay p99    [0.1 ms]
//      8 u16 delay max    [0.1 ms]
//     10 u16 time since the drone's newest pose [ms], 0xFFFF = none
//     12 u8  RAPTOR state  (castor_interfaces/RaptorState: 0 off, 1 refused, 2 engaging, 3 flying,
//                          4 returning, 5 leaving, 6 aborted)
//     13 u8  RAPTOR reason (RaptorState REASON_*)
//     14 u8  laps of the 8 (255 = 255 or more)
//     15 u8  0
//
// Status frame v3 (TEMPORARY, feat/flight-tests): v2, then
//   9  u8  sequence number of the last flight-test command heard
//  10  u16 datum id held (0 none)
//  and 24 bytes a drone: v2's 16, then its flight test (castor_interfaces/FlightTestState, <name>/system/test):
//     16 u8  state (0xFF = no report)   17 u8 reason
//     18 u8  flags: bits 0-1 test, bit2 RAPTOR, bit3 report fresh, bit4 armed, bit5 map frame, bit6 settled
//     19 u8  sequence number of the last command it took   20 u16 datum id it uses
//     22 i8  height error [cm, clamped]   23 u8 height above its take-off point [0.1 m]
//
// Flight-test frames (ground -> payload, TEMPORARY, feat/flight-tests), in the same listening windows:
//   0xCD  0 u8 0xCD  1 u8 1  2 u8 seq  3 u8 command (1 start, 2 hold, 3 land, 4 move, 5 abort)
//         4 u8 drones (bit 0 = drone 1; 0 = all)  5 u8 start: test / move: direction (1 fwd, 2 back, 3 left, 4 right)
//         6 u8 start: mode (0 Offboard, 1 RAPTOR)  7 u8 start: hover s / move: distance [0.1 m]       -> /team/test
//   0xCE  0 u8 0xCE  1 u8 1  2 u16 datum id  4 i32 lat [1e-7 deg]  8 i32 lon [1e-7 deg]  12 i32 alt [mm]  -> /team/datum
//
// Switch frame (ground -> payload), sent by the app right after each status frame, while this side
// listens (it listens all the time it is not sending):
//   0  u8  0xCB   1 u8 1 (version)   2 u8 seq   3 u8 RAPTOR switches (bit 0 = drone 1)
// It goes on to the drones as /team/raptor (zpub.c) while such frames keep coming.

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <RadioLib.h>
#include "hal/ESP-IDF/EspHal.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "lwip/ip4_addr.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
extern "C" {
#include "zpub.h"
#include "timesync.h"
#include "mavfc.h"
}
#include "lora_link.h"

#define LORA_FREQ_MHZ 866.0
#define LORA_BW_KHZ 125.0
#define LORA_SF 7
#define LORA_CR 5
#define LORA_SYNCWORD 0x12
#define LORA_PREAMBLE 8
#define LORA_TCXO_V 1.8

struct Pinout { const char *name; int nss, dio1, rst, busy, rxen; };
static const Pinout pinouts[] = {
    {"B2B connector kit", 41, 39, 42, 40, 38},
    {"pin header version", 5, 2, 3, 4, 6},
};

static EspHal *hal;
static Module *mod;
static SX1262 *radio;
static const Pinout *found;
static volatile bool enabled = true;
static int8_t tx_dbm = 14;
static uint32_t n_tx, n_fail, last_air_ms, last_len;
static int last_err;
static uint16_t seq;
static uint32_t n_rx, n_rx_bad;
static float last_rssi, last_snr;

static bool try_pinout(const Pinout &p)
{
    mod = new Module(hal, p.nss, p.dio1, p.rst, p.busy);
    radio = new SX1262(mod);
    int st = radio->begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNCWORD, tx_dbm, LORA_PREAMBLE, LORA_TCXO_V);
    printf("I lora: %s begin() = %d\n", p.name, st);
    if (st != RADIOLIB_ERR_NONE) { delete radio; delete mod; radio = nullptr; mod = nullptr; return false; }
    radio->setRfSwitchPins(p.rxen, RADIOLIB_NC);
    radio->setDio2AsRfSwitch(true);
    radio->setCRC(true);
    found = &p;
    return true;
}

static uint16_t tenths(float ms)
{
    if (ms < 0) return 0xFFFF;
    float v = ms * 10.0f + 0.5f;
    return v > 65534 ? 65534 : (uint16_t)v;
}

static void put16(uint8_t *b, uint16_t v) { b[0] = v & 0xFF; b[1] = v >> 8; }

// The drones' Wi-Fi: which station has the drone's address, and its signal.
static void wifi_of(const char *ip, bool *joined, int8_t *rssi)
{
    *joined = false; *rssi = 0;
    if (!ip[0]) return;
    wifi_sta_list_t sl;
    if (esp_wifi_ap_get_sta_list(&sl) != ESP_OK || sl.num == 0) return;
    esp_netif_pair_mac_ip_t pairs[ESP_WIFI_MAX_CONN_NUM];
    memset(pairs, 0, sizeof pairs);
    for (int i = 0; i < sl.num; i++) memcpy(pairs[i].mac, sl.sta[i].mac, 6);
    esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (!ap || esp_netif_dhcps_get_clients_by_mac(ap, sl.num, pairs) != ESP_OK) return;
    ip4_addr_t want;
    if (!ip4addr_aton(ip, &want)) return;
    for (int i = 0; i < sl.num; i++)
        if (pairs[i].ip.addr == want.addr) { *joined = true; *rssi = sl.sta[i].rssi; return; }
}

#define HEAD 12
#define PER 24

static size_t build(uint8_t *b)
{
    b[0] = 0xCA; b[1] = 3; put16(b + 2, seq++);
    b[4] = (zpub_streaming() ? 1 : 0) | (timesync_real() ? 2 : 0) | (mavfc_heard() ? 4 : 0) | (zpub_test_source() ? 8 : 0) |
           (zpub_enabled() ? 16 : 0) | (mavfc_armed() ? 32 : 0) | (timesync_from_gps() ? 64 : 0);
    int n = zpub_peer_count();
    b[5] = n;
    uint8_t mask, sq;
    bool fwd = zpub_raptor_forwarding(&mask, &sq);
    b[6] = fwd ? mask : 0;
    b[7] = fwd ? 1 : 0;
    b[8] = sq;
    b[9] = zpub_test_seq();
    put16(b + 10, zpub_datum_id());
    uint8_t *d = b + HEAD;
    for (int i = 0; i < n; i++, d += PER) {
        const char *name = zpub_peer_name(i);
        while (*name && (*name < '0' || *name > '9')) name++;
        d[0] = (uint8_t)atoi(name);
        bool joined; int8_t rssi;
        wifi_of(zpub_peer_ip(i), &joined, &rssi);
        zpub_link_t l;
        bool fresh = zpub_link(i, &l);
        // The Pi sends -1 for "no poses this second". A median a little below 0 is clock jitter (shown as
        // 0); below -2 ms the drone's clock is behind this one.
        bool poses = fresh && l.has_delay && l.delay_p50_ms != -1.f;
        bool behind = poses && l.delay_p50_ms < -2.f;
        bool dly = poses && !behind;
        if (dly) {
            if (l.delay_p50_ms < 0) l.delay_p50_ms = 0;
            if (l.delay_p99_ms < 0) l.delay_p99_ms = 0;
            if (l.delay_max_ms < 0) l.delay_max_ms = 0;
        }
        zpub_raptor_t r;
        bool rf = zpub_raptor(i, &r);
        d[1] = (joined ? 1 : 0) | (zpub_peer_up(i) ? 2 : 0) | (fresh ? 4 : 0) | (dly ? 8 : 0) |
               (rf ? 16 : 0) | (behind ? 32 : 0);
        d[2] = (uint8_t)rssi;
        d[3] = fresh ? (uint8_t)(l.rate_hz > 255 ? 255 : l.rate_hz + 0.5f) : 0;
        put16(d + 4, dly ? tenths(l.delay_p50_ms) : 0xFFFF);
        put16(d + 6, dly ? tenths(l.delay_p99_ms) : 0xFFFF);
        put16(d + 8, dly ? tenths(l.delay_max_ms) : 0xFFFF);
        uint16_t since = 0xFFFF;
        if (fresh && l.since_last_ms >= 0) since = l.since_last_ms > 65534 ? 65534 : (uint16_t)l.since_last_ms;
        put16(d + 10, since);
        d[12] = rf ? r.state : 0;
        d[13] = rf ? r.reason : 0;
        d[14] = rf ? (uint8_t)(r.laps > 255 ? 255 : r.laps) : 0;
        d[15] = 0;
        zpub_test_t t;
        if (zpub_test(i, &t)) {
            d[16] = t.state; d[17] = t.reason;
            d[18] = (t.test & 3) | (t.mode ? 4 : 0) | 8 | (t.armed ? 16 : 0) | (t.map_ok ? 32 : 0) | (t.settled ? 64 : 0);
            d[19] = t.seq_done;
            put16(d + 20, t.datum_id);
            int e = t.z_error_cm > 127 ? 127 : t.z_error_cm < -127 ? -127 : t.z_error_cm;
            d[22] = (uint8_t)(int8_t)e;
            float h = t.height * 10.0f + 0.5f;
            d[23] = h < 0 ? 0 : h > 255 ? 255 : (uint8_t)h;
        } else {
            memset(d + 16, 0, 8);
            d[16] = 0xFF;
        }
    }
    return HEAD + PER * n;
}

// A frame heard while listening: the app's switch frame, a flight-test command or the datum, or anything else
// (counted, ignored).
static void received(void)
{
    uint8_t b[64];
    size_t n = radio->getPacketLength();
    int st = radio->readData(b, n > sizeof b ? sizeof b : n);
    bool ok = st == RADIOLIB_ERR_NONE && n >= 2 && b[1] == 1;
    if (ok && n == 4 && b[0] == 0xCB) zpub_raptor_switch(b[3], b[2]);
    else if (ok && n == 8 && b[0] == 0xCD) ok = zpub_test_command(b[2], b[3], b[4], b[5], b[6], b[7]);
    else if (ok && n == 16 && b[0] == 0xCE) {
        uint16_t id; int32_t lat, lon, alt;
        memcpy(&id, b + 2, 2); memcpy(&lat, b + 4, 4); memcpy(&lon, b + 8, 4); memcpy(&alt, b + 12, 4);
        ok = id != 0 && id != 0xFFFF && lat >= -900000000 && lat <= 900000000 && lon >= -1800000000 && lon <= 1800000000;
        if (ok) zpub_datum_set(id, lat, lon, alt);
    } else ok = false;
    if (!ok) { n_rx_bad++; return; }
    n_rx++;
    last_rssi = radio->getRSSI();
    last_snr = radio->getSNR();
}

static void lora_task(void *)
{
    hal = new EspHal(7, 8, 9);
    while (!found) {
        for (const Pinout &p : pinouts) if (try_pinout(p)) break;
        if (!found) { printf("I lora: SX1262 not found on either pinout, trying again in 5 s\n"); vTaskDelay(pdMS_TO_TICKS(5000)); }
    }
    printf("I lora: radio OK (%s), %.1f MHz SF%d, %d dBm\n", found->name, LORA_FREQ_MHZ, LORA_SF, tx_dbm);
    uint8_t buf[HEAD + PER * 4];
    int64_t next = esp_timer_get_time();
    radio->startReceive();
    for (;;) {
        // Listen until the next status frame is due (the app answers each one at once).
        while (esp_timer_get_time() < next) {
            if (radio->getIrqFlags() & RADIOLIB_SX126X_IRQ_RX_DONE) {
                received();
                radio->startReceive();
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        next += 1000000;
        if (!enabled) continue;
        size_t n = build(buf);
        int64_t t0 = esp_timer_get_time();
        int st = radio->transmit(buf, n);
        last_air_ms = (esp_timer_get_time() - t0) / 1000;
        last_len = n;
        if (st == RADIOLIB_ERR_NONE) n_tx++; else { n_fail++; last_err = st; }
        radio->startReceive();
    }
}

extern "C" void lora_start(void)
{
    nvs_handle_t h;
    if (nvs_open("lora", NVS_READONLY, &h) == ESP_OK) {
        int8_t v; if (nvs_get_i8(h, "dbm", &v) == ESP_OK) tx_dbm = v;
        uint8_t e; if (nvs_get_u8(h, "on", &e) == ESP_OK) enabled = e;
        nvs_close(h);
    }
    xTaskCreatePinnedToCore(lora_task, "lora", 6144, NULL, 3, NULL, 0);
}

extern "C" void lora_status(void)
{
    printf(" lora=%s tx=%lu fail=%lu err=%d air=%lums len=%lu dbm=%d rx=%lu bad=%lu rssi=%.0f snr=%.1f", !found ? "none" : enabled ? "on" : "off",
           (unsigned long)n_tx, (unsigned long)n_fail, last_err, (unsigned long)last_air_ms, (unsigned long)last_len, tx_dbm,
           (unsigned long)n_rx, (unsigned long)n_rx_bad, last_rssi, last_snr);
}

static void save(void)
{
    nvs_handle_t h;
    if (nvs_open("lora", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i8(h, "dbm", tx_dbm); nvs_set_u8(h, "on", enabled);
    nvs_commit(h); nvs_close(h);
}

// Console: "lora on|off", "lora dbm N" (2-22; India 865-867 MHz allows up to 1 W ERP)
extern "C" bool lora_command(char *cmd, char *rest)
{
    if (strcmp(cmd, "lora")) return false;
    if (rest && !strcmp(rest, "on")) enabled = true;
    else if (rest && !strcmp(rest, "off")) enabled = false;
    else if (rest && !strncmp(rest, "dbm ", 4)) {
        int v = atoi(rest + 4);
        if (v < 2 || v > 22) { printf("I usage: lora dbm 2-22\n"); return true; }
        tx_dbm = v;
        if (radio) radio->setOutputPower(tx_dbm);
    } else if (rest) { printf("I usage: lora on|off|dbm N\n"); return true; }
    save();
    lora_status(); printf("\n");
    return true;
}
