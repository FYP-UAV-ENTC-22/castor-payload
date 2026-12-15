// Payload pose -> every drone Pi directly, with zenoh-pico.
//
// * One zenoh client session per Pi, over UDP: no Pi relays for another, nothing is resent.
// * The Pis are found by name (drone1.local ...) with mDNS, so a new DHCP address after an
//   ESP restart does not matter. A name is looked up again when a station joins, when its
//   sends keep failing, and every 30 s; a changed address re-opens that Pi's session.
// * Newest wins: the pose loop writes into one slot per Pi; each Pi has its own sender task.
//   If a Pi's sender is still busy when the next pose is ready, the old pose in the slot is
//   replaced (counted as "replaced"), so a slow Pi never gets a queue of stale poses from here
//   and never holds up the others. Publisher: best effort, express (no batching), real time.
//   (Below this, lwIP and the Wi-Fi driver still queue a few frames; the Pi subscriber must
//   keep only the last pose and drop poses older than an age limit - needs synced clocks.)
// * header.stamp = Unix time when the ESP clock is set (see timesync.c), else ESP uptime.
//
// Message: ROS 2 nav_msgs/Odometry, CDR little endian, key "payload/vehicle/odom".
// Test source for now: a synthetic pose at pub_hz; pose.covariance[0] = sequence number.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "nvs.h"
#include "mdns.h"
#include "esp_mac.h"
#include "zenoh-pico.h"
#include "zpub.h"
#include "timesync.h"

#define MAX_PEERS 4
#define KEYEXPR "payload/vehicle/odom"
#define RAPTOR_KEY "team/raptor"          // ROS /team/raptor (castor_interfaces/TeamCommand)
#define RAPTOR_FRESH_US 3000000           // forward the app's switches only while they keep coming
#define TEST_KEY "team/test"              // TEMPORARY (feat/flight-tests): /team/test, /team/datum (TeamCommand)
#define DATUM_KEY "team/datum"
#define TEST_REPEATS 4                    // a test command goes out 4 times, 0.5 s apart (the Pis ignore repeats)
#define MSG_MAX 1024

typedef struct {
    char name[24];                 // mDNS host name without .local
    char ip[16];                   // current address ("" = not found)
    z_owned_session_t sess;
    z_owned_publisher_t pub;
    volatile bool up;
    SemaphoreHandle_t lock;        // guards sess/pub (sender vs manager)
    // newest-wins slot
    uint8_t slot[MSG_MAX];
    size_t slot_len;
    volatile bool slot_full;
    SemaphoreHandle_t slot_lock;
    TaskHandle_t sender;
    // counters
    volatile uint32_t sent, fails, replaced, consec_fail, reopen;
    volatile int last_err;
    volatile uint32_t put_us_max;
    // what this Pi reports it receives: <name>/localization/payload_link (castor_interfaces/PayloadLink)
    z_owned_subscriber_t sub;
    bool has_sub;
    zpub_link_t link;
    // the app's RAPTOR switch out (team/raptor) and this Pi's RAPTOR state back (<name>/system/raptor)
    z_owned_publisher_t rpub;
    bool has_rpub;
    z_owned_subscriber_t rsub;
    bool has_rsub;
    zpub_raptor_t raptor;
    // flight tests (feat/flight-tests): team/test and team/datum out, <name>/system/test back
    z_owned_publisher_t tpub, dpub;
    bool has_tpub, has_dpub;
    z_owned_subscriber_t tsub;
    bool has_tsub;
    zpub_test_t test;
} peer_t;

static peer_t P[MAX_PEERS];
static int n_peers;
static volatile bool pub_on;        // stream running now (worked out by update_pub)
// "pub on" (default, kept over reboots): the stream starts by itself at power-up and runs
// whoever is on castor-wifi, the deploy laptop included. "pub off" stops it (later also a
// LoRa command from the app, e.g. for a deploy). "pub auto" (optional) = on except while a
// laptop listed by "deployers" is connected; never paused while the FC is armed (fc_armed is
// set by the FC MAVLink reader once it exists).
enum { MODE_OFF, MODE_ON, MODE_AUTO };
static volatile int pub_mode = MODE_ON;
static volatile bool fc_armed;
#define MAX_DEPLOYERS 4
static uint8_t dep_mac[MAX_DEPLOYERS][6];
static int n_dep;
static volatile uint32_t dep_here;  // bit i = deploy laptop i is connected
static volatile int pub_hz = 70;
// Where the pose comes from: the flight controller (default, mavfc.c) or a test pose at pub_hz.
static volatile bool src_test;
static volatile int64_t last_pub_us;
static volatile uint32_t seq;
static volatile bool kick;          // a station joined: look names up again soon

// ---------- CDR writer ----------
typedef struct { uint8_t *b; size_t n; } cdr_t;
static void al(cdr_t *c, size_t a) { while ((c->n - 4) % a) c->b[c->n++] = 0; }
static void u32(cdr_t *c, uint32_t v) { al(c, 4); memcpy(c->b + c->n, &v, 4); c->n += 4; }
static void f64(cdr_t *c, double v) { al(c, 8); memcpy(c->b + c->n, &v, 8); c->n += 8; }
static void str(cdr_t *c, const char *s) { uint32_t l = strlen(s) + 1; u32(c, l); memcpy(c->b + c->n, s, l); c->n += l; }

// q is w, x, y, z (ROS order on the wire is x, y, z, w). seq >= 0: test pose, written into
// pose.covariance[0] so a probe can count losses; real poses leave the covariance 0 (unknown).
static size_t odom_cdr(uint8_t *buf, int64_t t_us, int64_t sq, const double p[3], const double q[4], const double v[3],
                       const double w[3])
{
    cdr_t c = { buf, 0 };
    buf[0] = 0x00; buf[1] = 0x01; buf[2] = 0; buf[3] = 0;   // CDR_LE
    c.n = 4;
    u32(&c, (uint32_t)(t_us / 1000000)); u32(&c, (uint32_t)(t_us % 1000000) * 1000);
    str(&c, "odom");           // the payload FC's local frame (ENU), like a drone's vehicle/odom
    str(&c, "base_link");
    for (int i = 0; i < 3; i++) f64(&c, p[i]);
    f64(&c, q[1]); f64(&c, q[2]); f64(&c, q[3]); f64(&c, q[0]);
    for (int i = 0; i < 36; i++) f64(&c, i == 0 && sq >= 0 ? (double)sq : 0.0);
    for (int i = 0; i < 3; i++) f64(&c, v[i]);
    for (int i = 0; i < 3; i++) f64(&c, w[i]);
    for (int i = 0; i < 36; i++) f64(&c, 0.0);
    return c.n;
}

// ---------- settings ----------
static void save(void)
{
    nvs_handle_t h;
    if (nvs_open("zp", NVS_READWRITE, &h) != ESP_OK) return;
    char all[MAX_PEERS * 24 + 4] = "";
    for (int i = 0; i < n_peers; i++) { strcat(all, P[i].name); strcat(all, " "); }
    nvs_set_str(h, "names", all);
    nvs_set_i32(h, "hz", pub_hz);
    nvs_set_i32(h, "mode", pub_mode);
    nvs_set_u8(h, "test", src_test);
    nvs_set_blob(h, "dmac", dep_mac, n_dep * 6);
    nvs_commit(h); nvs_close(h);
}

static void set_names(char *all)
{
    n_peers = 0;
    for (char *t = strtok(all, " "); t && n_peers < MAX_PEERS; t = strtok(NULL, " ")) {
        char *dot = strstr(t, ".local"); if (dot) *dot = 0;
        snprintf(P[n_peers].name, sizeof P[0].name, "%s", t);
        P[n_peers].ip[0] = 0;
        n_peers++;
    }
}

void zpub_load(void)
{
    char all[MAX_PEERS * 24 + 4] = "drone1 drone2 drone3";
    nvs_handle_t h;
    if (nvs_open("zp", NVS_READONLY, &h) == ESP_OK) {
        size_t n = sizeof all; nvs_get_str(h, "names", all, &n);
        int32_t v; if (nvs_get_i32(h, "hz", &v) == ESP_OK) pub_hz = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) pub_mode = v;
        uint8_t t8; if (nvs_get_u8(h, "test", &t8) == ESP_OK) src_test = t8;
        size_t bl = sizeof dep_mac;
        if (nvs_get_blob(h, "dmac", dep_mac, &bl) == ESP_OK) n_dep = bl / 6;
        else n_dep = -1;
        nvs_close(h);
    } else n_dep = -1;
    if (n_dep < 0) n_dep = 0;
    set_names(all);
}

static void update_pub(const char *why)
{
    bool on = pub_mode == MODE_ON || (pub_mode == MODE_AUTO && (dep_here == 0 || fc_armed));
    if (on != pub_on) {
        pub_on = on;
        if (on) kick = true;
        printf("I pose stream %s (%s)\n", on ? "ON" : "PAUSED", why);
    }
}

void zpub_set_fc_armed(bool armed) { fc_armed = armed; update_pub(armed ? "FC armed" : "FC disarmed"); }

void zpub_station_event(const uint8_t mac[6], bool joined)
{
    if (joined) kick = true;
    for (int i = 0; i < n_dep; i++) {
        if (memcmp(mac, dep_mac[i], 6)) continue;
        if (joined) dep_here |= 1u << i; else dep_here &= ~(1u << i);
        update_pub(joined ? "deploy laptop joined" : "deploy laptop left");
    }
}


// ---------- sessions ----------
static void close_peer(peer_t *p)
{
    xSemaphoreTake(p->lock, portMAX_DELAY);
    if (p->up) {
        p->up = false;
        if (p->has_sub) { z_drop(z_move(p->sub)); p->has_sub = false; }
        if (p->has_rsub) { z_drop(z_move(p->rsub)); p->has_rsub = false; }
        if (p->has_rpub) { z_drop(z_move(p->rpub)); p->has_rpub = false; }
        if (p->has_tsub) { z_drop(z_move(p->tsub)); p->has_tsub = false; }
        if (p->has_tpub) { z_drop(z_move(p->tpub)); p->has_tpub = false; }
        if (p->has_dpub) { z_drop(z_move(p->dpub)); p->has_dpub = false; }
        z_drop(z_move(p->pub));
        z_drop(z_move(p->sess));
    }
    xSemaphoreGive(p->lock);
}

// PayloadLink CDR_LE: 4 B header, then stamp sec/nsec, robot_id, 4 x float32, pad 4, uint64 received.
static void on_link(z_loaned_sample_t *sample, void *ctx)
{
    peer_t *p = ctx;
    uint8_t b[64];
    z_bytes_reader_t r = z_bytes_get_reader(z_sample_payload(sample));
    size_t n = z_bytes_reader_read(&r, b, sizeof b);
    if (n < 44 || b[1] != 0x01) return;   // little-endian CDR only
    zpub_link_t l;
    memcpy(&l.robot_id, b + 4 + 8, 4);
    memcpy(&l.rate_hz, b + 4 + 12, 4);
    memcpy(&l.since_last_ms, b + 4 + 16, 4);
    memcpy(&l.max_gap_ms, b + 4 + 20, 4);
    memcpy(&l.stamp_age_ms, b + 4 + 24, 4);
    memcpy(&l.received, b + 4 + 32, 8);
    l.has_delay = n >= 56;
    l.delay_p50_ms = l.delay_p99_ms = l.delay_max_ms = -1;
    if (l.has_delay) {
        memcpy(&l.delay_p50_ms, b + 4 + 40, 4);
        memcpy(&l.delay_p99_ms, b + 4 + 44, 4);
        memcpy(&l.delay_max_ms, b + 4 + 48, 4);
    }
    l.got_us = esp_timer_get_time();
    p->link = l;
}

// RaptorState CDR_LE: 4 B header, stamp sec/nsec, frame_id (u32 length + bytes), align 4, robot_id u32,
// state u8, reason u8, laps u16, text.
static void on_raptor(z_loaned_sample_t *sample, void *ctx)
{
    peer_t *p = ctx;
    uint8_t b[160];
    z_bytes_reader_t r = z_bytes_get_reader(z_sample_payload(sample));
    size_t n = z_bytes_reader_read(&r, b, sizeof b);
    if (n < 4 + 12 || b[1] != 0x01) return;
    uint32_t flen;
    memcpy(&flen, b + 4 + 8, 4);
    size_t o = 4 + 12 + flen;                 // past frame_id
    o = 4 + ((o - 4 + 3) & ~(size_t)3);       // align 4 (relative to the data after the header)
    if (flen > 64 || o + 8 > n) return;
    zpub_raptor_t x;
    memcpy(&x.robot_id, b + o, 4);
    x.state = b[o + 4];
    x.reason = b[o + 5];
    memcpy(&x.laps, b + o + 6, 2);
    x.got_us = esp_timer_get_time();
    p->raptor = x;
}

// FlightTestState CDR_LE (feat/flight-tests): 4 B header, stamp, frame_id, align 4, robot_id u32, state u8,
// reason u8, test u8, seq_done u8, datum_id u16, z_error_cm i16, team_index u32, mode u8, map_ok, armed, settled
// (bool), applied u16, align 8, x y z yaw height f64, ...
static void on_test(z_loaned_sample_t *sample, void *ctx)
{
    peer_t *p = ctx;
    uint8_t b[192];
    z_bytes_reader_t r = z_bytes_get_reader(z_sample_payload(sample));
    size_t n = z_bytes_reader_read(&r, b, sizeof b);
    if (n < 4 + 12 || b[1] != 0x01) return;
    uint32_t flen;
    memcpy(&flen, b + 4 + 8, 4);
    if (flen > 64) return;
    size_t o = 4 + 12 + flen;
    o = 4 + ((o - 4 + 3) & ~(size_t)3);
    size_t h = 4 + ((o + 22 - 4 + 7) & ~(size_t)7) + 32;   // height
    if (h + 8 > n) return;
    zpub_test_t x;
    x.state = b[o + 4]; x.reason = b[o + 5]; x.test = b[o + 6]; x.seq_done = b[o + 7];
    memcpy(&x.datum_id, b + o + 8, 2);
    memcpy(&x.z_error_cm, b + o + 10, 2);
    x.mode = b[o + 16]; x.map_ok = b[o + 17]; x.armed = b[o + 18]; x.settled = b[o + 19];
    double height;
    memcpy(&height, b + h, 8);
    x.height = (float)height;
    x.got_us = esp_timer_get_time();
    p->test = x;
}

static void open_peer(peer_t *p)
{
    char loc[64];
    snprintf(loc, sizeof loc, "udp/%s:7447", p->ip);
    z_owned_config_t cfg;
    z_config_default(&cfg);
    zp_config_insert(z_loan_mut(cfg), Z_CONFIG_MODE_KEY, "client");
    zp_config_insert(z_loan_mut(cfg), Z_CONFIG_CONNECT_KEY, loc);
    int64_t t0 = esp_timer_get_time();
    xSemaphoreTake(p->lock, portMAX_DELAY);
    if (z_open(&p->sess, z_move(cfg), NULL) < 0) {
        xSemaphoreGive(p->lock);
        printf("Z %s %s: open failed\n", p->name, loc);
        return;
    }
    z_view_keyexpr_t ke;
    z_view_keyexpr_from_str_unchecked(&ke, KEYEXPR);
    z_publisher_options_t o;
    z_publisher_options_default(&o);
    o.congestion_control = Z_CONGESTION_CONTROL_DROP;
    o.is_express = true;
    o.priority = Z_PRIORITY_REAL_TIME;
    o.reliability = Z_RELIABILITY_BEST_EFFORT;
    if (z_declare_publisher(z_loan(p->sess), &p->pub, z_loan(ke), &o) < 0) {
        z_drop(z_move(p->sess));
        xSemaphoreGive(p->lock);
        printf("Z %s %s: publisher failed\n", p->name, loc);
        return;
    }
    char lk[64];
    snprintf(lk, sizeof lk, "%.23s/localization/payload_link", p->name);
    z_view_keyexpr_t lke;
    z_view_keyexpr_from_str_unchecked(&lke, lk);
    z_owned_closure_sample_t cb;
    z_closure(&cb, on_link, NULL, p);
    p->has_sub = z_declare_subscriber(z_loan(p->sess), &p->sub, z_loan(lke), z_move(cb), NULL) == 0;
    if (!p->has_sub) printf("Z %s: payload_link subscriber failed\n", p->name);
    z_view_keyexpr_t rke;
    z_view_keyexpr_from_str_unchecked(&rke, RAPTOR_KEY);
    z_publisher_options_t ro;
    z_publisher_options_default(&ro);
    ro.congestion_control = Z_CONGESTION_CONTROL_DROP;
    ro.is_express = true;
    ro.reliability = Z_RELIABILITY_BEST_EFFORT;   // repeated twice a second anyway
    p->has_rpub = z_declare_publisher(z_loan(p->sess), &p->rpub, z_loan(rke), &ro) == 0;
    if (!p->has_rpub) printf("Z %s: team/raptor publisher failed\n", p->name);
    char sk[64];
    snprintf(sk, sizeof sk, "%.23s/system/raptor", p->name);
    z_view_keyexpr_t ske;
    z_view_keyexpr_from_str_unchecked(&ske, sk);
    z_owned_closure_sample_t rcb;
    z_closure(&rcb, on_raptor, NULL, p);
    p->has_rsub = z_declare_subscriber(z_loan(p->sess), &p->rsub, z_loan(ske), z_move(rcb), NULL) == 0;
    if (!p->has_rsub) printf("Z %s: system/raptor subscriber failed\n", p->name);
    // flight tests (feat/flight-tests)
    z_view_keyexpr_t tke, dke;
    z_view_keyexpr_from_str_unchecked(&tke, TEST_KEY);
    z_view_keyexpr_from_str_unchecked(&dke, DATUM_KEY);
    p->has_tpub = z_declare_publisher(z_loan(p->sess), &p->tpub, z_loan(tke), &ro) == 0;
    p->has_dpub = z_declare_publisher(z_loan(p->sess), &p->dpub, z_loan(dke), &ro) == 0;
    if (!p->has_tpub || !p->has_dpub) printf("Z %s: team/test or team/datum publisher failed\n", p->name);
    char tk[64];
    snprintf(tk, sizeof tk, "%.23s/system/test", p->name);
    z_view_keyexpr_t tske;
    z_view_keyexpr_from_str_unchecked(&tske, tk);
    z_owned_closure_sample_t tcb;
    z_closure(&tcb, on_test, NULL, p);
    p->has_tsub = z_declare_subscriber(z_loan(p->sess), &p->tsub, z_loan(tske), z_move(tcb), NULL) == 0;
    if (!p->has_tsub) printf("Z %s: system/test subscriber failed\n", p->name);
    p->up = true; p->consec_fail = 0; p->reopen++;
    xSemaphoreGive(p->lock);
    printf("Z %s %s: open in %lld ms\n", p->name, loc, (esp_timer_get_time() - t0) / 1000);
}

static bool resolve(peer_t *p, char *ip_out)
{
    esp_ip4_addr_t a = { 0 };
    if (mdns_query_a(p->name, 1500, &a) != ESP_OK || a.addr == 0) return false;
    snprintf(ip_out, 16, IPSTR, IP2STR(&a));
    return true;
}

// Looks the names up and keeps one session per Pi on the right address.
static void manager_task(void *arg)
{
    int64_t last_full = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (!pub_on) {
            for (int i = 0; i < n_peers; i++) close_peer(&P[i]);
            continue;
        }
        int64_t now = esp_timer_get_time();
        bool all = kick || now - last_full > 30000000;
        if (all) { kick = false; last_full = now; }
        for (int i = 0; i < n_peers; i++) {
            peer_t *p = &P[i];
            bool need = all || !p->up || p->consec_fail > 70;   // ~1 s of failed sends
            if (!need) continue;
            char ip[16];
            if (!resolve(p, ip)) {
                if (!p->up) printf("Z %s.local: not found\n", p->name);
                continue;
            }
            if (strcmp(ip, p->ip) || !p->up || p->consec_fail > 70) {
                if (p->up && strcmp(ip, p->ip)) printf("Z %s.local moved %s -> %s\n", p->name, p->ip, ip);
                close_peer(p);
                strcpy(p->ip, ip);
                open_peer(p);
            }
        }
    }
}

// One per Pi: sends whatever is newest in its slot.
static void sender_task(void *arg)
{
    peer_t *p = arg;
    uint8_t *buf = malloc(MSG_MAX);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(p->slot_lock, portMAX_DELAY);
        if (!p->slot_full) { xSemaphoreGive(p->slot_lock); continue; }
        size_t n = p->slot_len;
        memcpy(buf, p->slot, n);
        p->slot_full = false;
        xSemaphoreGive(p->slot_lock);

        xSemaphoreTake(p->lock, portMAX_DELAY);
        if (!p->up) { xSemaphoreGive(p->lock); p->fails++; continue; }
        z_owned_bytes_t pl;
        z_bytes_copy_from_buf(&pl, buf, n);
        int64_t a = esp_timer_get_time();
        z_result_t r = z_publisher_put(z_loan(p->pub), z_move(pl), NULL);
        uint32_t d = esp_timer_get_time() - a;
        xSemaphoreGive(p->lock);
        if (d > p->put_us_max) p->put_us_max = d;
        if (r < 0) { p->fails++; p->consec_fail++; p->last_err = r; }
        else { p->sent++; p->consec_fail = 0; }
    }
}

// Puts one serialised pose into every drone's slot (newest wins) and wakes the senders.
static void fan_out(const uint8_t *buf, size_t n)
{
        for (int i = 0; i < n_peers; i++) {
            peer_t *p = &P[i];
            if (!p->up) continue;
            xSemaphoreTake(p->slot_lock, portMAX_DELAY);
            if (p->slot_full) p->replaced++;          // the older pose was never sent: newest wins
            memcpy(p->slot, buf, n); p->slot_len = n; p->slot_full = true;
            xSemaphoreGive(p->slot_lock);
            xTaskNotifyGive(p->sender);
        }
        seq++;
        last_pub_us = esp_timer_get_time();
}

void zpub_publish(int64_t t_us, const double p[3], const double q[4], const double v_body[3], const double w[3])
{
    static uint8_t buf[MSG_MAX];
    if (!pub_on || src_test) return;
    fan_out(buf, odom_cdr(buf, t_us, -1, p, q, v_body, w));
}

static void pose_task(void *arg)
{
    static uint8_t buf[MSG_MAX];
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        int period = 1000 / (pub_hz > 0 ? pub_hz : 1);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(period));
        if (!pub_on || !src_test) continue;
        int64_t t = timesync_valid() ? timesync_unix_us() : esp_timer_get_time();
        double s = esp_timer_get_time() / 1e6;
        double pos[3] = { 2.0 * __builtin_sin(s * 0.5), 2.0 * __builtin_cos(s * 0.5), 1.5 };
        double q[4] = { __builtin_cos(s * 0.25), 0, 0, __builtin_sin(s * 0.25) };
        double v[3] = { __builtin_cos(s * 0.5), -__builtin_sin(s * 0.5), 0 };
        double w[3] = { 0, 0, 0.25 };
        fan_out(buf, odom_cdr(buf, t, seq, pos, q, v, w));
    }
}

// ---------- the app's RAPTOR switch ----------
// The app sends every drone's switch over LoRa after each status frame (lora_link.cpp). Here it goes on to
// every drone as /team/raptor, TeamCommand "figure8" with robot_ids = the drones switched on, twice a second,
// but only while the app's frames keep arriving: if LoRa goes quiet, the drones stop hearing it and, after
// their own timeout, fly back to the centre of the 8 and leave RAPTOR (castor-main raptor8).
static volatile uint8_t raptor_mask, raptor_seq;
static volatile int64_t raptor_at_us;
static volatile uint32_t raptor_sent, raptor_fail;

void zpub_raptor_switch(uint8_t mask, uint8_t sq)
{
    raptor_mask = mask; raptor_seq = sq;
    raptor_at_us = esp_timer_get_time();
}

bool zpub_raptor_forwarding(uint8_t *mask, uint8_t *sq)
{
    *mask = raptor_mask; *sq = raptor_seq;
    return raptor_at_us && esp_timer_get_time() - raptor_at_us < RAPTOR_FRESH_US;
}

static size_t teamcmd_cdr_text(uint8_t *buf, const char *text, uint8_t mask)
{
    cdr_t c = { buf, 0 };
    buf[0] = 0x00; buf[1] = 0x01; buf[2] = 0; buf[3] = 0;   // CDR_LE
    c.n = 4;
    int64_t t = timesync_valid() ? timesync_unix_us() : esp_timer_get_time();
    u32(&c, (uint32_t)(t / 1000000)); u32(&c, (uint32_t)(t % 1000000) * 1000);
    str(&c, text);
    uint32_t ids[8], k = 0;
    for (int i = 0; i < 8; i++) if (mask >> i & 1) ids[k++] = i + 1;   // bit 0 = drone 1
    u32(&c, k);
    for (uint32_t i = 0; i < k; i++) u32(&c, ids[i]);
    return c.n;
}

static size_t teamcmd_cdr(uint8_t *buf, uint8_t mask) { return teamcmd_cdr_text(buf, "figure8", mask); }

static void raptor_task(void *arg)
{
    uint8_t buf[64];
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(500));
        uint8_t mask, sq;
        if (!zpub_raptor_forwarding(&mask, &sq)) continue;
        size_t n = teamcmd_cdr(buf, mask);
        for (int i = 0; i < n_peers; i++) {
            peer_t *p = &P[i];
            xSemaphoreTake(p->lock, portMAX_DELAY);
            if (p->up && p->has_rpub) {
                z_owned_bytes_t pl;
                z_bytes_copy_from_buf(&pl, buf, n);
                if (z_publisher_put(z_loan(p->rpub), z_move(pl), NULL) < 0) raptor_fail++; else raptor_sent++;
            }
            xSemaphoreGive(p->lock);
        }
    }
}

// ---------- flight tests (TEMPORARY, feat/flight-tests) ----------
// The app's 0xCD frame becomes /team/test, TeamCommand "test <seq> start <test> <mode> <hold_s>" /
// "test <seq> move <fwd|back|left|right> <m>" / "test <seq> hold|land|abort", robot_ids = the drones in it
// (castor-main castor_supervisor flight_test parses it). It goes out 4 times, 0.5 s apart, the first within 0.5 s; the
// Pis take each sequence number once. The datum (0xCE) is kept in NVS and goes out once a second for good.
static char test_text[64];
static volatile uint8_t test_mask, test_seq_last;
static volatile int test_left;                 // repeats still to send
static volatile bool test_any;
static volatile uint32_t test_sent, test_fail, datum_sent;
static volatile uint16_t datum_id;
static volatile int32_t datum_lat, datum_lon, datum_alt;
static SemaphoreHandle_t test_lock;

static void put_all(bool datum, const uint8_t *buf, size_t n)
{
    for (int i = 0; i < n_peers; i++) {
        peer_t *p = &P[i];
        xSemaphoreTake(p->lock, portMAX_DELAY);
        bool has = datum ? p->has_dpub : p->has_tpub;
        if (p->up && has) {
            z_owned_bytes_t pl;
            z_bytes_copy_from_buf(&pl, buf, n);
            z_result_t r = z_publisher_put(datum ? z_loan(p->dpub) : z_loan(p->tpub), z_move(pl), NULL);
            if (datum) datum_sent++;
            else if (r < 0) test_fail++; else test_sent++;
        }
        xSemaphoreGive(p->lock);
    }
}

bool zpub_test_command(uint8_t sq, uint8_t cmd, uint8_t mask, uint8_t a, uint8_t b, uint8_t c)
{
    static const char *cmds[] = { "", "start", "hold", "land", "move", "abort" };
    static const char *dirs[] = { "", "fwd", "back", "left", "right" };
    if (test_any && sq == test_seq_last) return true;     // the app sends each command 3 times
    if (cmd < 1 || cmd > 5 || (cmd == 1 && (a < 1 || a > 2 || b > 1)) || (cmd == 4 && (a < 1 || a > 4))) return false;
    char t[64];
    if (cmd == 1) snprintf(t, sizeof t, "test %u start %u %u %u", sq, a, b, c);
    else if (cmd == 4) snprintf(t, sizeof t, "test %u move %s %u.%u", sq, dirs[a], c / 10, c % 10);
    else snprintf(t, sizeof t, "test %u %s", sq, cmds[cmd]);
    xSemaphoreTake(test_lock, portMAX_DELAY);
    strcpy(test_text, t);
    test_mask = mask; test_seq_last = sq; test_any = true;
    test_left = TEST_REPEATS;
    xSemaphoreGive(test_lock);
    printf("I flight test: %s (drones 0x%02x)\n", t, mask);
    return true;
}

uint8_t zpub_test_seq(void) { return test_seq_last; }
uint16_t zpub_datum_id(void) { return datum_id; }

void zpub_datum_set(uint16_t id, int32_t lat, int32_t lon, int32_t alt)
{
    if (id == 0 || id == 0xFFFF) return;
    bool changed = id != datum_id || lat != datum_lat || lon != datum_lon || alt != datum_alt;
    datum_lat = lat; datum_lon = lon; datum_alt = alt; datum_id = id;
    if (!changed) return;
    printf("I datum %04x: %ld %ld %ld (1e-7 deg, 1e-7 deg, mm)\n", id, (long)lat, (long)lon, (long)alt);
    nvs_handle_t h;
    if (nvs_open("zp", NVS_READWRITE, &h) != ESP_OK) return;
    int32_t v[4] = { id, lat, lon, alt };
    nvs_set_blob(h, "datum", v, sizeof v);
    nvs_commit(h); nvs_close(h);
}

static void datum_load(void)
{
    nvs_handle_t h;
    if (nvs_open("zp", NVS_READONLY, &h) != ESP_OK) return;
    int32_t v[4]; size_t n = sizeof v;
    if (nvs_get_blob(h, "datum", v, &n) == ESP_OK && n == sizeof v) {
        datum_id = (uint16_t)v[0]; datum_lat = v[1]; datum_lon = v[2]; datum_alt = v[3];
    }
    nvs_close(h);
}

static void test_task(void *arg)
{
    uint8_t buf[160];
    int tick = 0;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(500));
        char t[64]; uint8_t mask = 0; bool send = false;
        xSemaphoreTake(test_lock, portMAX_DELAY);
        if (test_left > 0) { test_left--; strcpy(t, test_text); mask = test_mask; send = true; }
        xSemaphoreGive(test_lock);
        if (send) put_all(false, buf, teamcmd_cdr_text(buf, t, mask));
        if (++tick % 2 == 0 && datum_id) {
            char d[80];
            int32_t la = datum_lat, lo = datum_lon, al = datum_alt;
            snprintf(d, sizeof d, "datum %04x %s%ld.%07ld %s%ld.%07ld %s%ld.%03ld", datum_id,
                     la < 0 ? "-" : "", labs(la) / 10000000L, labs(la) % 10000000L,
                     lo < 0 ? "-" : "", labs(lo) / 10000000L, labs(lo) % 10000000L,
                     al < 0 ? "-" : "", labs(al) / 1000L, labs(al) % 1000L);
            put_all(true, buf, teamcmd_cdr_text(buf, d, 0));
        }
    }
}

// Newest flight-test state from Pi i, if it came in the last 1.5 s (the Pi sends it at 10 Hz).
bool zpub_test(int i, zpub_test_t *out)
{
    if (i < 0 || i >= n_peers || P[i].test.got_us == 0 || esp_timer_get_time() - P[i].test.got_us > 1500000) return false;
    *out = P[i].test;
    return true;
}

// Newest RAPTOR state from Pi i, if it came in the last 1.5 s (the Pi sends it at 5 Hz).
bool zpub_raptor(int i, zpub_raptor_t *out)
{
    if (i < 0 || i >= n_peers || P[i].raptor.got_us == 0 || esp_timer_get_time() - P[i].raptor.got_us > 1500000) return false;
    *out = P[i].raptor;
    return true;
}

void zpub_start(void)
{
    mdns_init();
    mdns_hostname_set("castor-payload");
    for (int i = 0; i < MAX_PEERS; i++) {
        P[i].lock = xSemaphoreCreateMutex();
        P[i].slot_lock = xSemaphoreCreateMutex();
        char nm[12]; snprintf(nm, sizeof nm, "zsend%d", i);
        xTaskCreatePinnedToCore(sender_task, nm, 6144, &P[i], 13, &P[i].sender, 1);
    }
    xTaskCreatePinnedToCore(pose_task, "zpose", 4096, NULL, 12, NULL, 1);
    xTaskCreatePinnedToCore(manager_task, "zmgr", 6144, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(raptor_task, "zraptor", 4096, NULL, 7, NULL, 0);
    test_lock = xSemaphoreCreateMutex();
    datum_load();
    xTaskCreatePinnedToCore(test_task, "ztest", 4096, NULL, 7, NULL, 0);
    update_pub("start");
}

// Newest report from Pi i, if it came in the last 3 s (for the status line and the LoRa uplink).
bool zpub_link(int i, zpub_link_t *out)
{
    if (i < 0 || i >= n_peers || P[i].link.got_us == 0 || esp_timer_get_time() - P[i].link.got_us > 3000000) return false;
    *out = P[i].link;
    return true;
}

int zpub_peer_count(void) { return n_peers; }
const char *zpub_peer_ip(int i) { return i >= 0 && i < n_peers ? P[i].ip : ""; }
bool zpub_peer_up(int i) { return i >= 0 && i < n_peers && P[i].up; }
bool zpub_streaming(void) { return pub_on && last_pub_us && esp_timer_get_time() - last_pub_us < 500000; }
bool zpub_enabled(void) { return pub_on; }
bool zpub_test_source(void) { return src_test; }
const char *zpub_peer_name(int i) { return i >= 0 && i < n_peers ? P[i].name : ""; }

void zpub_status(void)
{
    static const char *mn[] = { "off", "on", "auto" };
    printf(" pub=%d src=%s mode=%s deploy=%s armed=%d hz=%d seq=%lu", pub_on, src_test ? "test" : "fc", mn[pub_mode], dep_here ? "yes" : "no", fc_armed, pub_hz, (unsigned long)seq);
    for (int i = 0; i < n_peers; i++) {
        peer_t *p = &P[i];
        printf(" [%s %s %s sent=%lu fail=%lu repl=%lu reopen=%lu err=%d putmax=%lu]", p->name, p->ip[0] ? p->ip : "-",
               p->up ? "up" : "down", (unsigned long)p->sent, (unsigned long)p->fails, (unsigned long)p->replaced,
               (unsigned long)p->reopen, p->last_err, (unsigned long)p->put_us_max);
        p->put_us_max = 0;
        zpub_link_t l;
        if (zpub_link(i, &l)) printf(" [%s link rx=%.0fHz last=%.0fms gap=%.0fms age=%.0fms p50=%.1f p99=%.1f max=%.1f total=%llu]", p->name,
                                     l.rate_hz, l.since_last_ms, l.max_gap_ms, l.stamp_age_ms, l.delay_p50_ms, l.delay_p99_ms,
                                     l.delay_max_ms, (unsigned long long)l.received);
        else printf(" [%s link none]", p->name);
        zpub_raptor_t x;
        if (zpub_raptor(i, &x)) printf(" [%s raptor state=%u reason=%u laps=%u]", p->name, x.state, x.reason, x.laps);
    }
    uint8_t m, sq;
    bool f = zpub_raptor_forwarding(&m, &sq);
    printf(" raptor_switch=%s mask=0x%02x seq=%u sent=%lu fail=%lu", f ? "fresh" : "stale", m, sq,
           (unsigned long)raptor_sent, (unsigned long)raptor_fail);
    printf(" test_seq=%u sent=%lu fail=%lu datum=%04x sent=%lu", test_seq_last, (unsigned long)test_sent,
           (unsigned long)test_fail, datum_id, (unsigned long)datum_sent);
    for (int i = 0; i < n_peers; i++) {
        zpub_test_t x;
        if (zpub_test(i, &x)) printf(" [%s test %u state=%u reason=%u seq=%u datum=%04x h=%.2f dz=%dcm]", P[i].name, x.test,
                                     x.state, x.reason, x.seq_done, x.datum_id, x.height, x.z_error_cm);
    }
}

// Console: "names drone1 drone2 drone3", "pub on|off", "hz N", "raptor MASK"
bool zpub_command(char *cmd, char *rest)
{
    if (!strcmp(cmd, "names")) {
        if (pub_on) { printf("I pub off first\n"); return true; }
        set_names(rest ? rest : (char *)"");
        save(); printf("I %d names saved\n", n_peers); return true;
    }
    if (!strcmp(cmd, "pub")) {
        if (rest && !strcmp(rest, "on")) pub_mode = MODE_ON;
        else if (rest && !strcmp(rest, "off")) pub_mode = MODE_OFF;
        else if (rest && !strcmp(rest, "auto")) pub_mode = MODE_AUTO;
        else { printf("I usage: pub on|off|auto\n"); return true; }
        save(); update_pub("console");
        printf("I pub mode %s, stream %s\n", rest, pub_on ? "on" : "paused"); return true;
    }
    if (!strcmp(cmd, "deployers")) {   // "deployers aa:bb:cc:dd:ee:ff ..." (none = list)
        if (rest) {
            n_dep = 0;
            for (char *t = strtok(rest, " "); t && n_dep < MAX_DEPLOYERS; t = strtok(NULL, " ")) {
                unsigned m[6];
                if (sscanf(t, "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) continue;
                for (int k = 0; k < 6; k++) dep_mac[n_dep][k] = m[k];
                n_dep++;
            }
            dep_here = 0; save(); update_pub("deployers changed");
        }
        for (int i = 0; i < n_dep; i++) printf("I deployer " MACSTR "%s\n", MAC2STR(dep_mac[i]), (dep_here >> i) & 1 ? " (here)" : "");
        return true;
    }
    if (!strcmp(cmd, "src")) {   // "src fc" (default) or "src test"
        if (rest && !strcmp(rest, "test")) src_test = true;
        else if (rest && !strcmp(rest, "fc")) src_test = false;
        save(); printf("I pose source: %s\n", src_test ? "test pose" : "flight controller"); return true;
    }
    if (!strcmp(cmd, "raptor")) {   // "raptor MASK": as if the app had sent it now (bench test; lasts 3 s)
        if (!rest) { printf("I usage: raptor MASK (bit 0 = drone 1; 0 = all off)\n"); return true; }
        zpub_raptor_switch((uint8_t)strtol(rest, NULL, 0), 0);
        printf("I raptor switches 0x%02x for 3 s\n", raptor_mask); return true;
    }
    // Bench (feat/flight-tests): "test start 1 0 10" | "test move fwd 5" | "test hold|land|abort", to every drone,
    // as if the app had sent it; "datum" shows the datum, "datum clear" forgets it.
    if (!strcmp(cmd, "test")) {
        static uint8_t bench_seq = 200;
        char w[8] = "", x[8] = ""; int a = 0, b = 0, c = 0; float m = 0;
        if (!rest || sscanf(rest, "%7s", w) != 1) { printf("I usage: test start 1|2 0|1 HOLD_S | move fwd|back|left|right M | hold | land | abort\n"); return true; }
        bool ok = false;
        bench_seq++;
        if (!strcmp(w, "start") && sscanf(rest, "%*s %d %d %d", &a, &b, &c) == 3) ok = zpub_test_command(bench_seq, 1, 0, a, b, c);
        else if (!strcmp(w, "move") && sscanf(rest, "%*s %7s %f", x, &m) == 2) {
            int d = !strcmp(x, "fwd") ? 1 : !strcmp(x, "back") ? 2 : !strcmp(x, "left") ? 3 : !strcmp(x, "right") ? 4 : 0;
            ok = m > 0 && m <= 20 && zpub_test_command(bench_seq, 4, 0, d, 0, (uint8_t)(m * 10 + 0.5f));
        }
        else if (!strcmp(w, "hold")) ok = zpub_test_command(bench_seq, 2, 0, 0, 0, 0);
        else if (!strcmp(w, "land")) ok = zpub_test_command(bench_seq, 3, 0, 0, 0, 0);
        else if (!strcmp(w, "abort")) ok = zpub_test_command(bench_seq, 5, 0, 0, 0, 0);
        if (!ok) printf("I test: not a valid command\n");
        return true;
    }
    if (!strcmp(cmd, "datum")) {
        if (rest && !strcmp(rest, "clear")) {
            datum_id = 0;
            nvs_handle_t h;
            if (nvs_open("zp", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_key(h, "datum"); nvs_commit(h); nvs_close(h); }
        }
        if (datum_id) printf("I datum %04x: %ld %ld %ld (1e-7 deg, 1e-7 deg, mm), sent %lu\n", datum_id, (long)datum_lat,
                             (long)datum_lon, (long)datum_alt, (unsigned long)datum_sent);
        else printf("I no datum\n");
        return true;
    }
    if (!strcmp(cmd, "hz")) {
        int v = rest ? atoi(rest) : 0;
        if (v >= 1 && v <= 200) { pub_hz = v; save(); }
        printf("I hz %d\n", pub_hz); return true;
    }
    return false;
}
