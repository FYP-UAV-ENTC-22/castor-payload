// Time for the field network: the Pis have no internet on castor-wifi, so the ESP is their
// clock (SNTP, UDP 123). What matters is that all drones agree (zenoh rejects messages stamped
// more than 500 ms ahead of the receiver), not that the time is exactly right, so the ESP
// always serves a time:
//   real:  console "time <unix seconds>" (the laptop's NTP time), later the payload FC's GPS
//          time (MAVLink SYSTEM_TIME) -> timesync_set_unix_us(). Stratum 2 (GPS: 1).
//   own:   after power-up, before a real time: the time it last saved (every 5 min, in NVS),
//          or the firmware's build time if none. Never far behind, so Pi clocks do not jump
//          back to 1970. Stratum 10.

#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "timesync.h"

#define NTP_UNIX_OFFSET 2208988800ULL

static volatile bool g_valid;
static volatile char g_src[5] = "OWN ";
static volatile bool g_real;
static volatile uint32_t g_requests;
static volatile int64_t g_set_at_us;

bool timesync_valid(void) { return g_valid; }
bool timesync_real(void) { return g_real; }
bool timesync_from_gps(void) { return g_real && !strncmp((const char *)g_src, "GPS", 3); }

int64_t timesync_unix_us(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (int64_t)tv.tv_sec * 1000000 + tv.tv_usec;
}

void timesync_set_unix_us(int64_t us, const char *src)
{
    struct timeval tv = { .tv_sec = us / 1000000, .tv_usec = us % 1000000 };
    settimeofday(&tv, NULL);
    for (int i = 0; i < 4; i++) g_src[i] = src[i] ? src[i] : ' ';
    g_valid = true;
    g_real = strncmp(src, "OWN", 3) != 0;
    g_set_at_us = esp_timer_get_time();
}

static void save_now(void)
{
    nvs_handle_t h;
    if (nvs_open("ts", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i64(h, "last", timesync_unix_us() / 1000000);
    nvs_commit(h); nvs_close(h);
}

static int64_t build_unix(void)
{
    static const char *mon = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char m[4]; int d, y, hh, mm, ss;
    sscanf(__DATE__, "%3s %d %d", m, &d, &y);
    sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss);
    struct tm t = { .tm_year = y - 1900, .tm_mon = (int)((strstr(mon, m) - mon) / 3), .tm_mday = d,
                    .tm_hour = hh, .tm_min = mm, .tm_sec = ss };
    return (int64_t)mktime(&t);   // local = UTC on the ESP; build machine's zone, close enough
}

static void own_time_at_boot(void)
{
    if (timesync_unix_us() > 1700000000LL * 1000000) {   // kept over a restart (not a power cut)
        timesync_set_unix_us(timesync_unix_us(), "OWN ");
        return;
    }
    int64_t last = 0;
    nvs_handle_t h;
    if (nvs_open("ts", NVS_READONLY, &h) == ESP_OK) { nvs_get_i64(h, "last", &last); nvs_close(h); }
    // The saved time when there is one (it was real when saved, and is at most 5 min old plus the
    // time the power was off). The build time only on a fresh ESP: __DATE__/__TIME__ are the build
    // machine's local time, so take its UTC offset off (BUILD_UTC_OFFSET_S from CMake).
    int64_t b = build_unix() - BUILD_UTC_OFFSET_S;
    timesync_set_unix_us((last > 0 ? last : b) * 1000000, "OWN ");
    printf("I time: own clock from %s\n", last > 0 ? "last saved time" : "firmware build time");
}

static void save_task(void *arg)
{
    for (;;) { vTaskDelay(pdMS_TO_TICKS(300000)); save_now(); }
}

static void put_ts(uint8_t *p, int64_t unix_us)
{
    uint32_t s = (uint32_t)(unix_us / 1000000 + NTP_UNIX_OFFSET);
    uint32_t f = (uint32_t)(((uint64_t)(unix_us % 1000000) << 32) / 1000000);
    p[0] = s >> 24; p[1] = s >> 16; p[2] = s >> 8; p[3] = s;
    p[4] = f >> 24; p[5] = f >> 16; p[6] = f >> 8; p[7] = f;
}

static void sntp_task(void *arg)
{
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(123), .sin_addr.s_addr = htonl(INADDR_ANY) };
    bind(s, (struct sockaddr *)&a, sizeof a);
    uint8_t q[68], r[48];
    for (;;) {
        struct sockaddr_in from; socklen_t fl = sizeof from;
        int n = recvfrom(s, q, sizeof q, 0, (struct sockaddr *)&from, &fl);
        int64_t rx = timesync_unix_us();
        if (n < 48 || (q[0] & 7) != 3) continue;          // client requests only
        g_requests++;
        memset(r, 0, sizeof r);
        uint8_t vn = (q[0] >> 3) & 7;
        if (!g_valid) {
            r[0] = (3 << 6) | (vn << 3) | 4;                 // LI 3 = not synchronised
            r[1] = 16;
        } else {
            r[0] = (0 << 6) | (vn << 3) | 4;
            r[1] = !g_real ? 10 : strncmp((const char *)g_src, "GPS", 3) ? 2 : 1;
            memcpy(r + 12, (const void *)g_src, 4);          // reference id
            put_ts(r + 16, timesync_unix_us());              // reference time
        }
        r[2] = q[2];                                         // poll
        r[3] = (uint8_t)-20;                                 // precision ~1 us
        memcpy(r + 24, q + 40, 8);                           // originate = client's transmit
        put_ts(r + 32, rx);                                  // receive
        put_ts(r + 40, timesync_unix_us());                  // transmit
        sendto(s, r, sizeof r, 0, (struct sockaddr *)&from, fl);
    }
}

void timesync_start(void)
{
    own_time_at_boot();
    xTaskCreatePinnedToCore(sntp_task, "sntp", 3072, NULL, 14, NULL, 1);
    xTaskCreatePinnedToCore(save_task, "tsave", 2560, NULL, 2, NULL, 0);
}

void timesync_status(void)
{
    printf(" time=%s src=%.4s ntp_req=%lu", g_real ? "real" : "own", (const char *)g_src, (unsigned long)g_requests);
}

bool timesync_command(char *cmd, char *rest)
{
    if (strcmp(cmd, "time")) return false;
    if (!rest) { printf("I time %s %.6f\n", g_valid ? "ok" : "unset", timesync_unix_us() / 1e6); return true; }
    double t = atof(rest);
    if (t < 1.7e9) { printf("I usage: time <unix seconds>\n"); return true; }
    int64_t before = timesync_unix_us();
    timesync_set_unix_us((int64_t)(t * 1e6), "LAPT");
    save_now();
    printf("I time set from laptop, step %.3f s\n", (timesync_unix_us() - before) / 1e6);
    return true;
}
