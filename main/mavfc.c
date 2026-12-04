// The payload's flight controller (ArduCopter on the BLITZ F745, SERIAL1 = MAVLink2 921600) on UART1:
// XIAO D6 / GPIO43 = ESP TX -> FC RX1, D7 / GPIO44 = ESP RX <- FC TX1, common GND.
//
// * Asks the FC for its pose at 70 Hz (MAV_CMD_SET_MESSAGE_INTERVAL; again every 3 s while a
//   message comes slower than asked, e.g. after an FC reboot): ATTITUDE_QUATERNION (31) and
//   LOCAL_POSITION_NED (32), plus GLOBAL_POSITION_INT (33) 5 Hz and SYSTEM_TIME (2) 1 Hz.
// * Each LOCAL_POSITION_NED with an ATTITUDE_QUATERNION less than 50 ms old becomes one
//   nav_msgs/Odometry for the drones (zpub_publish), converted like the drones' own odometry
//   (castor_vehicle_interface frames.hpp): pose in ENU (frame "odom" = the FC's local frame),
//   orientation ENU/FLU, linear and angular velocity in the body frame (FLU), stamp = arrival time
//   on the shared clock. LOCAL_POSITION_NED only comes once the FC's EKF has an origin (GPS), so
//   without GPS (indoors) nothing is published: the drones then see the pose as stale.
// * HEARTBEAT: armed state (zpub_set_fc_armed). SYSTEM_TIME with GPS time sets the ESP clock
//   (the drones' time server) once, then only when it is more than 1 s off (see case 2).
// Only the messages above are checked (CRC with their crc_extra); everything else is skipped.

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "mavfc.h"
#include "zpub.h"
#include "timesync.h"

#define FC_UART UART_NUM_1
#define FC_BAUD 921600
#define MY_SYSID 11
#define MY_COMPID 191        // MAV_COMP_ID_ONBOARD_COMPUTER
#define POSE_INTERVAL_US 14285

static const struct { uint32_t id; uint8_t crc_extra; uint8_t len; } KNOWN[] = {
    { 0, 50, 9 }, { 2, 137, 12 }, { 31, 246, 48 }, { 32, 185, 28 }, { 33, 104, 28 }, { 77, 143, 10 }, { 22, 220, 25 },
};

static struct {
    float q[4], rates[3]; int64_t t_att;
    float pos[3], vel[3]; int64_t t_lpos;
    int32_t lat, lon, alt; int64_t t_gpos;
    uint8_t sysid, base_mode; int64_t t_hb;
    uint64_t unix_us;
} fc = { .sysid = 10 };

static uint64_t rx_bytes, tx_bytes, frames, crc_bad, n_att, n_lpos, n_gpos, n_hb, n_time, n_pub, n_req, n_ack_bad;
static uint64_t last_n_att, last_n_lpos, last_n_pub;
static float hz_att, hz_lpos, hz_pub;
static uint8_t tx_seq;
static int last_ack_cmd = -1, last_ack_res = -1;

static uint16_t crc_acc(uint8_t b, uint16_t crc)
{
    uint8_t t = b ^ (uint8_t)(crc & 0xff);
    t ^= t << 4;
    return (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4);
}

// ---------- sending ----------
static void send_msg(uint32_t id, uint8_t crc_extra, const uint8_t *pl, uint8_t len)
{
    uint8_t f[12 + 255];
    f[0] = 0xFD; f[1] = len; f[2] = 0; f[3] = 0; f[4] = tx_seq++; f[5] = MY_SYSID; f[6] = MY_COMPID;
    f[7] = id & 0xFF; f[8] = (id >> 8) & 0xFF; f[9] = (id >> 16) & 0xFF;
    memcpy(f + 10, pl, len);
    uint16_t crc = 0xFFFF;
    for (int i = 1; i < 10 + len; i++) crc = crc_acc(f[i], crc);
    crc = crc_acc(crc_extra, crc);
    f[10 + len] = crc & 0xFF; f[11 + len] = crc >> 8;
    tx_bytes += uart_write_bytes(FC_UART, f, 12 + len);
}

static void command_long(uint16_t cmd, float p1, float p2)
{
    uint8_t pl[33] = { 0 };
    memcpy(pl + 0, &p1, 4); memcpy(pl + 4, &p2, 4);
    pl[28] = cmd & 0xFF; pl[29] = cmd >> 8; pl[30] = fc.sysid; pl[31] = 1; pl[32] = 0;
    send_msg(76, 152, pl, 33);
    n_req++;
}

static void heartbeat(void)
{
    uint8_t pl[9] = { 0 };
    pl[4] = 18;    // MAV_TYPE_ONBOARD_CONTROLLER
    pl[5] = 8;     // MAV_AUTOPILOT_INVALID
    pl[8] = 3;     // mavlink version
    send_msg(0, 50, pl, 9);
}

// ---------- pose out ----------
typedef double V3[3];
typedef double Q4[4];
static void qmul(const Q4 a, const Q4 b, Q4 r)
{
    r[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    r[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    r[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    r[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static void publish_pose(int64_t now_us)
{
    const double s = sqrt(0.5);
    const Q4 ned_to_enu = { 0, s, s, 0 }, flu_to_frd = { 0, 1, 0, 0 };
    Q4 qn = { fc.q[0], fc.q[1], fc.q[2], fc.q[3] }, t, q;
    qmul(ned_to_enu, qn, t);
    qmul(t, flu_to_frd, q);
    if (q[0] < 0) for (int i = 0; i < 4; i++) q[i] = -q[i];
    V3 p = { fc.pos[1], fc.pos[0], -fc.pos[2] };
    V3 v_enu = { fc.vel[1], fc.vel[0], -fc.vel[2] };
    // world -> body: rotate by the conjugate of q
    Q4 qc = { q[0], -q[1], -q[2], -q[3] }, pv = { 0, v_enu[0], v_enu[1], v_enu[2] }, a, b;
    qmul(qc, pv, a);
    qmul(a, q, b);
    V3 v_body = { b[1], b[2], b[3] };
    V3 w = { fc.rates[0], -fc.rates[1], -fc.rates[2] };
    zpub_publish(now_us, p, q, v_body, w);
    n_pub++;
}

// ---------- receiving ----------
static void handle(uint32_t id, const uint8_t *pl, int64_t now)
{
    switch (id) {
    case 0: {   // HEARTBEAT from the autopilot (not from a GCS or us)
        if (pl[5] == 8) break;
        fc.base_mode = pl[6];
        fc.t_hb = now; n_hb++;
        bool armed = fc.base_mode & 0x80;
        static bool was;
        if (armed != was || n_hb == 1) zpub_set_fc_armed(armed);
        was = armed;
        break;
    }
    case 2: {   // SYSTEM_TIME
        uint64_t u; memcpy(&u, pl, 8);
        n_time++;
        fc.unix_us = u;
        if (u > 1700000000ULL * 1000000) {   // the FC has GPS time
            // Set the clock from GPS once, then leave it alone unless it is more than 1 s off. Every
            // step moves the pose stamps under the drones, whose clocks follow this one over NTP but
            // only slowly (systemd-timesyncd slews offsets under ~0.4 s over minutes): re-stepping on
            // 20 ms, as before, left them tens to hundreds of ms off, and the pose delays they
            // measure came out negative or far too large (outdoor test 2026-12-04). The drones need
            // to agree with this clock, not with UTC to the millisecond; the crystal drifts ~0.1 s/h.
            int64_t off = (int64_t)u - timesync_unix_us();
            static int64_t last_set;
            if ((!timesync_from_gps() || llabs(off) > 1000000) && now - last_set > 10000000) {
                timesync_set_unix_us((int64_t)u, "GPS ");
                last_set = now;
                printf("I time set from the FC's GPS, step %.3f s\n", off / 1e6);
            }
        }
        break;
    }
    case 31: memcpy(fc.q, pl + 4, 16); memcpy(fc.rates, pl + 20, 12); fc.t_att = now; n_att++; break;
    case 32:
        memcpy(fc.pos, pl + 4, 12); memcpy(fc.vel, pl + 16, 12); fc.t_lpos = now; n_lpos++;
        if (now - fc.t_att < 50000) publish_pose(timesync_valid() ? timesync_unix_us() : now);
        break;
    case 33: memcpy(&fc.lat, pl + 4, 4); memcpy(&fc.lon, pl + 8, 4); memcpy(&fc.alt, pl + 12, 4); fc.t_gpos = now; n_gpos++; break;
    case 22: {   // PARAM_VALUE (answer to "fc param NAME")
        float v; memcpy(&v, pl, 4);
        char name[17] = { 0 }; memcpy(name, pl + 8, 16);
        printf("I fc param %s = %g\n", name, v);
        break;
    }
    case 77: {
        uint16_t c; memcpy(&c, pl, 2);
        last_ack_cmd = c; last_ack_res = pl[2];
        if (pl[2] != 0) n_ack_bad++;
        break;
    }
    }
}

typedef struct { uint8_t buf[300]; int n, need; bool v2; } parser_t;

static void feed(parser_t *ps, uint8_t b, int64_t now)
{
    if (ps->n == 0) {
        if (b != 0xFD && b != 0xFE) return;
        ps->v2 = b == 0xFD;
        ps->buf[ps->n++] = b;
        ps->need = ps->v2 ? 10 : 6;
        return;
    }
    ps->buf[ps->n++] = b;
    if (ps->n == 2) {   // length known
        int len = b;
        ps->need = (ps->v2 ? 10 : 6) + len + 2;
        return;
    }
    if (ps->v2 && ps->n == 3 && (b & 1)) ps->need += 13;   // signed: skip the signature
    if (ps->n < ps->need) return;
    // a whole frame
    uint8_t *f = ps->buf;
    int len = f[1], hdr = ps->v2 ? 10 : 6;
    uint32_t id = ps->v2 ? (f[7] | f[8] << 8 | f[9] << 16) : f[5];
    ps->n = 0;
    for (size_t k = 0; k < sizeof KNOWN / sizeof KNOWN[0]; k++) {
        if (KNOWN[k].id != id) continue;
        uint16_t crc = 0xFFFF;
        for (int i = 1; i < hdr + len; i++) crc = crc_acc(f[i], crc);
        crc = crc_acc(KNOWN[k].crc_extra, crc);
        if ((crc & 0xFF) != f[hdr + len] || (crc >> 8) != f[hdr + len + 1]) { crc_bad++; return; }
        frames++;
        uint8_t pl[64] = { 0 };   // MAVLink2 drops trailing zeros: pad back
        memcpy(pl, f + hdr, len > 64 ? 64 : len);
        if (id == 0 && pl[5] != 8) fc.sysid = ps->v2 ? f[5] : f[3];
        handle(id, pl, now);
        return;
    }
}

static uint8_t raw[96];
static int raw_n;

static void rx_task(void *arg)
{
    static uint8_t buf[512];
    static parser_t ps;
    for (;;) {
        int n = uart_read_bytes(FC_UART, buf, sizeof buf, pdMS_TO_TICKS(5));
        if (n <= 0) continue;
        rx_bytes += n;
        for (int i = 0; i < n; i++) { raw[raw_n % sizeof raw] = buf[i]; raw_n++; }
        int64_t now = esp_timer_get_time();
        for (int i = 0; i < n; i++) feed(&ps, buf[i], now);
    }
}

// Asks for the streams while they come slower than wanted; 1 Hz heartbeat; rates for the status.
static void ctl_task(void *arg)
{
    int tick = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        tick++;
        hz_att = n_att - last_n_att; last_n_att = n_att;
        hz_lpos = n_lpos - last_n_lpos; last_n_lpos = n_lpos;
        hz_pub = n_pub - last_n_pub; last_n_pub = n_pub;
        heartbeat();
        int64_t now = esp_timer_get_time();
        if (now - fc.t_hb > 3000000 || tick % 3) continue;   // no FC heard, or not a request second
        if (hz_att < 60) command_long(511, 31, POSE_INTERVAL_US);
        if (hz_lpos < 60) command_long(511, 32, POSE_INTERVAL_US);
        if (now - fc.t_gpos > 1000000) command_long(511, 33, 200000);
        if (n_time == 0 || tick % 30 == 0) command_long(511, 2, 1000000);
    }
}

void mavfc_start(void)
{
    uart_config_t u = { .baud_rate = FC_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT };
    uart_driver_install(FC_UART, 4096, 2048, 0, NULL, 0);
    uart_param_config(FC_UART, &u);
    uart_set_pin(FC_UART, 43, 44, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    xTaskCreatePinnedToCore(rx_task, "fc_rx", 4096, NULL, 15, NULL, 1);
    xTaskCreatePinnedToCore(ctl_task, "fc_ctl", 3072, NULL, 5, NULL, 0);
}

bool mavfc_armed(void) { return mavfc_heard() && (fc.base_mode & 0x80); }
bool mavfc_heard(void) { return fc.t_hb && esp_timer_get_time() - fc.t_hb < 3000000; }
bool mavfc_pose_live(void) { return fc.t_lpos && esp_timer_get_time() - fc.t_lpos < 500000; }

void mavfc_status(void)
{
    int64_t now = esp_timer_get_time();
    printf(" fc=%s sys=%u armed=%d rx=%llu ok=%llu crcbad=%llu att=%.0fHz lpos=%.0fHz pub=%.0fHz gpos=%s time=%s req=%llu ack=%d/%d",
           mavfc_heard() ? "ok" : fc.t_hb ? "lost" : "none", fc.sysid, (fc.base_mode & 0x80) != 0,
           (unsigned long long)rx_bytes, (unsigned long long)frames, (unsigned long long)crc_bad, hz_att, hz_lpos, hz_pub,
           fc.t_gpos && now - fc.t_gpos < 2000000 ? "ok" : "no", fc.unix_us > 1700000000ULL * 1000000 ? "gps" : "no",
           (unsigned long long)n_req, last_ack_cmd, last_ack_res);
}

bool mavfc_command(char *cmd, char *rest)
{
    if (strcmp(cmd, "fc")) return false;
    if (rest && !strncmp(rest, "param ", 6)) {   // read one parameter (PARAM_REQUEST_READ), answer printed
        uint8_t pl[20] = { 0 };
        int16_t idx = -1; memcpy(pl, &idx, 2);
        pl[2] = fc.sysid; pl[3] = 1;
        memcpy(pl + 4, rest + 6, strnlen(rest + 6, 16));
        send_msg(20, 214, pl, 20);
        return true;
    }
    if (rest && !strncmp(rest, "set ", 4)) {   // "fc set NAME VALUE": PARAM_SET (FC saves it), answer printed
        char name[17] = { 0 };
        float v;
        if (sscanf(rest + 4, "%16s %f", name, &v) != 2) { printf("I usage: fc set NAME VALUE\n"); return true; }
        uint8_t pl[23] = { 0 };
        memcpy(pl, &v, 4); pl[4] = fc.sysid; pl[5] = 1;
        memcpy(pl + 6, name, strnlen(name, 16));
        pl[22] = 9;   // MAV_PARAM_TYPE_REAL32 (ArduPilot takes every parameter as float)
        send_msg(23, 168, pl, 23);
        return true;
    }
    if (rest && !strcmp(rest, "reboot")) {   // only while disarmed
        if (fc.base_mode & 0x80) { printf("I fc is armed: not rebooting\n"); return true; }
        command_long(246, 1, 0);   // MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, reboot the autopilot
        printf("I fc reboot sent\n");
        return true;
    }
    if (rest && !strncmp(rest, "baud ", 5)) {   // try another speed (not saved)
        int b = atoi(rest + 5);
        uart_set_baudrate(FC_UART, b);
        uart_flush_input(FC_UART);
        raw_n = 0;
        printf("I fc baud %d\n", b);
        return true;
    }
    if (rest && !strcmp(rest, "raw")) {   // the last bytes from the FC, oldest first
        int n = raw_n < (int)sizeof raw ? raw_n : (int)sizeof raw;
        printf("I fc raw (%d of %d bytes):", n, raw_n);
        for (int i = 0; i < n; i++) printf(" %02x", raw[(raw_n - n + i) % sizeof raw]);
        printf("\n");
        return true;
    }
    int64_t now = esp_timer_get_time();
    printf("I fc: heartbeat %s, attitude %.0f Hz (last %lld ms), local position %.0f Hz (last %lld ms), published %.0f Hz\n",
           mavfc_heard() ? "ok" : "none", hz_att, fc.t_att ? (now - fc.t_att) / 1000 : -1, hz_lpos,
           fc.t_lpos ? (now - fc.t_lpos) / 1000 : -1, hz_pub);
    printf("I fc: q %.3f %.3f %.3f %.3f  pos %.2f %.2f %.2f  vel %.2f %.2f %.2f  lat %.7f lon %.7f\n", fc.q[0], fc.q[1], fc.q[2],
           fc.q[3], fc.pos[0], fc.pos[1], fc.pos[2], fc.vel[0], fc.vel[1], fc.vel[2], fc.lat / 1e7, fc.lon / 1e7);
    return true;
}
