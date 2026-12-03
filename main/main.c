// ESP32-S3 router test for the CASTOR field network.
// Soft AP (tuned like ESP-IDF's iperf example) that the laptop and the Pis join; the laptop
// sends to the Pis THROUGH the ESP, which is what a deploy over the ESP does.
//
// USB console commands (one per line):
//   bw 20|40          set AP bandwidth, then deauth all stations so they rejoin with it
//   ch N              set primary channel (1-13), restarts the AP
//   ssid NAME PSK     set network name/password (saved), restarts the AP; PSK is never printed
//   load on|off       extra load: UART1 921600 TX 70 Hz x 200 B + RX parse + CRC (FC stand-in)
//   status            print the status line now
//   reboot
// A status line "S ..." is printed every second. Settings are kept in NVS.
//
// TCP 5007: sink (laptop->ESP), TCP 5008: source (ESP->laptop), UDP 5005: echo, for the
// one-hop comparison with Kiran's numbers.

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "lwip/sockets.h"
#include "zpub.h"
#include "timesync.h"
#include "lora_link.h"

static esp_netif_t *ap_netif;
static char g_ssid[33] = "castor-test";
static char g_psk[65] = "castor@entc";
static int g_ch = 6;
static int g_bw = 20;
static volatile bool g_load = false;
static volatile uint64_t tcp_in_bytes, tcp_out_bytes, uart_tx_bytes, uart_rx_bytes;
static volatile uint32_t sta_join, sta_leave;

// ---------- settings ----------
static void load_settings(void)
{
    nvs_handle_t h;
    if (nvs_open("rt", NVS_READONLY, &h) != ESP_OK) return;
    size_t n = sizeof g_ssid; nvs_get_str(h, "ssid", g_ssid, &n);
    n = sizeof g_psk; nvs_get_str(h, "psk", g_psk, &n);
    int32_t v;
    if (nvs_get_i32(h, "ch", &v) == ESP_OK) g_ch = v;
    if (nvs_get_i32(h, "bw", &v) == ESP_OK) g_bw = v;
    nvs_close(h);
}

static void save_settings(void)
{
    nvs_handle_t h;
    if (nvs_open("rt", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, "ssid", g_ssid);
    nvs_set_str(h, "psk", g_psk);
    nvs_set_i32(h, "ch", g_ch);
    nvs_set_i32(h, "bw", g_bw);
    nvs_commit(h);
    nvs_close(h);
}

// ---------- Wi-Fi ----------
static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *e = data;
        sta_join++;
        zpub_station_event(e->mac, true);
        printf("E join " MACSTR " aid=%d\n", MAC2STR(e->mac), e->aid);
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *e = data;
        sta_leave++;
        zpub_station_event(e->mac, false);
        printf("E leave " MACSTR " reason=%d\n", MAC2STR(e->mac), e->reason);
    }
}

static void apply_bw(void)
{
    wifi_bandwidth_t bw = g_bw == 40 ? WIFI_BW_HT40 : WIFI_BW_HT20;
    esp_err_t e1 = esp_wifi_set_bandwidth(WIFI_IF_AP, bw);
    wifi_second_chan_t sec = g_bw == 40 ? (g_ch <= 4 ? WIFI_SECOND_CHAN_ABOVE : WIFI_SECOND_CHAN_BELOW)
                                        : WIFI_SECOND_CHAN_NONE;
    esp_err_t e2 = esp_wifi_set_channel(g_ch, sec);
    wifi_bandwidth_t got = 0;
    esp_wifi_get_bandwidth(WIFI_IF_AP, &got);
    uint8_t pri = 0; wifi_second_chan_t s2 = 0;
    esp_wifi_get_channel(&pri, &s2);
    printf("I bw set %d: set_bandwidth=%s set_channel=%s -> bw=%d ch=%d second=%d\n", g_bw,
           esp_err_to_name(e1), esp_err_to_name(e2), got == WIFI_BW_HT40 ? 40 : 20, pri, s2);
}

static void start_ap(void)
{
    wifi_config_t c = { 0 };
    memcpy(c.ap.ssid, g_ssid, strlen(g_ssid));
    c.ap.ssid_len = strlen(g_ssid);
    memcpy(c.ap.password, g_psk, strlen(g_psk));
    c.ap.channel = g_ch;
    c.ap.max_connection = 8;
    c.ap.authmode = WIFI_AUTH_WPA2_PSK;
    c.ap.pairwise_cipher = WIFI_CIPHER_TYPE_CCMP;
    c.ap.pmf_cfg.capable = true;
    c.ap.pmf_cfg.required = false;
    c.ap.beacon_interval = 100;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &c));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    esp_wifi_set_bandwidth(WIFI_IF_AP, g_bw == 40 ? WIFI_BW_HT40 : WIFI_BW_HT20);
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
    apply_bw();
    printf("I AP up ssid=%s ch=%d bw=%d\n", g_ssid, g_ch, g_bw);
}

static void restart_ap(void)
{
    esp_wifi_stop();
    start_ap();
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ap_netif = esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    start_ap();
}

// ---------- one-hop endpoints ----------
static int listen_tcp(int port)
{
    int s = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY) };
    bind(s, (struct sockaddr *)&a, sizeof a);
    listen(s, 2);
    return s;
}

static void tcp_sink(void *arg)
{
    static uint8_t buf[8192];
    int ls = listen_tcp(5007);
    for (;;) {
        int c = accept(ls, NULL, NULL);
        if (c < 0) continue;
        int n;
        while ((n = recv(c, buf, sizeof buf, 0)) > 0) tcp_in_bytes += n;
        close(c);
    }
}

static void tcp_source(void *arg)
{
    static uint8_t buf[8192];
    memset(buf, 0x55, sizeof buf);
    int ls = listen_tcp(5008);
    for (;;) {
        int c = accept(ls, NULL, NULL);
        if (c < 0) continue;
        struct timeval tv = { .tv_sec = 3 };
        setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        int n;
        while ((n = send(c, buf, sizeof buf, 0)) > 0) tcp_out_bytes += n;
        close(c);
    }
}

static void udp_echo(void *arg)
{
    static uint8_t buf[1600];
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(5005), .sin_addr.s_addr = htonl(INADDR_ANY) };
    bind(s, (struct sockaddr *)&a, sizeof a);
    for (;;) {
        struct sockaddr_in from; socklen_t fl = sizeof from;
        int n = recvfrom(s, buf, sizeof buf, 0, (struct sockaddr *)&from, &fl);
        if (n > 0) sendto(s, buf, n, 0, (struct sockaddr *)&from, fl);
    }
}

// ---------- load: flight-controller UART stand-in ----------
#define LOAD_UART UART_NUM_1
static uint16_t crc_x25(const uint8_t *p, int n, uint16_t crc)
{
    while (n--) {   // MAVLink X.25 CRC, byte by byte like a real parser
        uint8_t t = *p++ ^ (uint8_t)(crc & 0xff);
        t ^= t << 4;
        crc = (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4);
    }
    return crc;
}

static void load_tx(void *arg)
{
    static uint8_t frame[200];
    for (int i = 0; i < sizeof frame; i++) frame[i] = i;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(14));        // ~70 Hz
        if (!g_load) continue;
        frame[0] = 0xFD;
        uint16_t c = crc_x25(frame + 1, sizeof frame - 3, 0xffff);
        frame[sizeof frame - 2] = c & 0xff; frame[sizeof frame - 1] = c >> 8;
        uart_tx_bytes += uart_write_bytes(LOAD_UART, frame, sizeof frame);
    }
}

static void load_rx(void *arg)
{
    static uint8_t buf[512];
    uint16_t crc = 0xffff;
    for (;;) {
        int n = uart_read_bytes(LOAD_UART, buf, sizeof buf, pdMS_TO_TICKS(20));
        if (n > 0) { uart_rx_bytes += n; crc = crc_x25(buf, n, crc); }
    }
}

static void load_init(void)
{
    uart_config_t u = { .baud_rate = 921600, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
    uart_driver_install(LOAD_UART, 4096, 4096, 0, NULL, 0);
    uart_param_config(LOAD_UART, &u);
    uart_set_pin(LOAD_UART, 43, 44, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);   // XIAO D6 TX, D7 RX
    xTaskCreatePinnedToCore(load_tx, "load_tx", 3072, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(load_rx, "load_rx", 3072, NULL, 10, NULL, 1);
}

// ---------- status ----------
static void status_line(void)
{
    static int64_t last_t;
    static uint32_t last_idle[2];
    static uint64_t last_in, last_out;
    int64_t now = esp_timer_get_time();
    double dt = last_t ? (now - last_t) / 1e6 : 1;

    int cpu[2] = { -1, -1 };
    UBaseType_t nt = uxTaskGetNumberOfTasks();
    TaskStatus_t *ts = malloc(sizeof(TaskStatus_t) * (nt + 2));
    if (ts) {
        nt = uxTaskGetSystemState(ts, nt + 2, NULL);
        for (int core = 0; core < 2; core++) {
            TaskHandle_t idle = xTaskGetIdleTaskHandleForCore(core);
            for (UBaseType_t i = 0; i < nt; i++) if (ts[i].xHandle == idle) {
                uint32_t d = ts[i].ulRunTimeCounter - last_idle[core];
                last_idle[core] = ts[i].ulRunTimeCounter;
                if (last_t) { int busy = 100 - (int)(d / ((now - last_t) / 100.0)); cpu[core] = busy < 0 ? 0 : busy; }
            }
        }
        free(ts);
    }

    wifi_bandwidth_t bw = 0; esp_wifi_get_bandwidth(WIFI_IF_AP, &bw);
    uint8_t pri = 0; wifi_second_chan_t sec = 0; esp_wifi_get_channel(&pri, &sec);
    wifi_sta_list_t sl = { 0 };
    esp_wifi_ap_get_sta_list(&sl);
    esp_netif_pair_mac_ip_t pairs[ESP_WIFI_MAX_CONN_NUM];
    for (int i = 0; i < sl.num; i++) memcpy(pairs[i].mac, sl.sta[i].mac, 6);
    if (sl.num) esp_netif_dhcps_get_clients_by_mac(ap_netif, sl.num, pairs);

    uint64_t in = tcp_in_bytes, out = tcp_out_bytes;
    printf("S t=%lld bw=%d ch=%d/%d sta=%d heap=%lu min=%lu cpu0=%d cpu1=%d esp_in=%.1f esp_out=%.1f load=%d uart_tx=%llu joins=%lu leaves=%lu",
           now / 1000000, bw == WIFI_BW_HT40 ? 40 : 20, pri, sec, sl.num,
           (unsigned long)esp_get_free_heap_size(), (unsigned long)esp_get_minimum_free_heap_size(),
           cpu[0], cpu[1], (in - last_in) * 8 / dt / 1e6, (out - last_out) * 8 / dt / 1e6,
           g_load, uart_tx_bytes, (unsigned long)sta_join, (unsigned long)sta_leave);
    zpub_status();
    timesync_status();
    lora_status();
    printf(" |");
    for (int i = 0; i < sl.num; i++)
        printf(" %02x:%02x " IPSTR " %d n=%d", sl.sta[i].mac[4], sl.sta[i].mac[5], IP2STR(&pairs[i].ip),
               sl.sta[i].rssi, sl.sta[i].phy_11n);
    printf("\n");
    last_t = now; last_in = in; last_out = out;
}

static void status_task(void *arg)
{
    for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); status_line(); }
}

// ---------- console ----------
static void console_task(void *arg)
{
    char line[160];
    for (;;) {
        if (!fgets(line, sizeof line, stdin)) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        line[strcspn(line, "\r\n")] = 0;
        char *cmd = strtok(line, " ");
        if (!cmd) continue;
        if (!strcmp(cmd, "bw")) {
            char *a = strtok(NULL, " ");
            int v = a ? atoi(a) : 0;
            if (v != 20 && v != 40) { printf("I usage: bw 20|40\n"); continue; }
            g_bw = v; save_settings();
            int64_t t0 = esp_timer_get_time();
            apply_bw();
            esp_wifi_deauth_sta(0);          // all stations rejoin and negotiate the new width
            printf("I bw switched to %d in %lld ms, stations deauthed\n", v, (esp_timer_get_time() - t0) / 1000);
        } else if (!strcmp(cmd, "ch")) {
            char *a = strtok(NULL, " ");
            int v = a ? atoi(a) : 0;
            if (v < 1 || v > 13) { printf("I usage: ch 1-13\n"); continue; }
            g_ch = v; save_settings(); restart_ap();
        } else if (!strcmp(cmd, "ssid")) {
            char *n = strtok(NULL, " "), *p = strtok(NULL, " ");
            if (!n || !p || strlen(n) > 32 || strlen(p) < 8 || strlen(p) > 63) { printf("I usage: ssid NAME PSK(8-63)\n"); continue; }
            strcpy(g_ssid, n); strcpy(g_psk, p); save_settings(); restart_ap();
        } else if (!strcmp(cmd, "load")) {
            char *a = strtok(NULL, " ");
            g_load = a && !strcmp(a, "on");
            printf("I load %s\n", g_load ? "on" : "off");
        } else if (!strcmp(cmd, "status")) {
            status_line();
        } else if (!strcmp(cmd, "reboot")) {
            esp_restart();
        } else {
            char *rest = strtok(NULL, "");
            if (!zpub_command(cmd, rest) && !timesync_command(cmd, rest) && !lora_command(cmd, rest)) printf("I unknown: %s\n", cmd);
        }
    }
}

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    usb_serial_jtag_driver_config_t uj = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    usb_serial_jtag_driver_install(&uj);
    usb_serial_jtag_vfs_use_driver();
    usb_serial_jtag_vfs_set_rx_line_endings(ESP_LINE_ENDINGS_LF);
    setvbuf(stdin, NULL, _IONBF, 0);
    setvbuf(stdout, NULL, _IOLBF, 0);

    load_settings();
    printf("I esp32 router test, ssid=%s ch=%d bw=%d\n", g_ssid, g_ch, g_bw);
    wifi_init();
    load_init();
    zpub_load();
    zpub_start();
    timesync_start();
    lora_start();
    xTaskCreatePinnedToCore(tcp_sink, "sink", 4096, NULL, 15, NULL, 1);
    xTaskCreatePinnedToCore(tcp_source, "source", 4096, NULL, 15, NULL, 1);
    xTaskCreatePinnedToCore(udp_echo, "echo", 4096, NULL, 15, NULL, 1);
    xTaskCreate(status_task, "status", 4096, NULL, 5, NULL);
    xTaskCreate(console_task, "console", 4096, NULL, 5, NULL);
}
