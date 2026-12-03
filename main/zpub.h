#pragma once
#ifdef __cplusplus
extern "C" {
#endif
#include <stdbool.h>
#include <stdint.h>
void zpub_load(void);
void zpub_start(void);
void zpub_status(void);
bool zpub_command(char *cmd, char *rest);
void zpub_station_event(const uint8_t mac[6], bool joined);
void zpub_set_fc_armed(bool armed);
typedef struct {
    uint32_t robot_id;
    float rate_hz, since_last_ms, max_gap_ms, stamp_age_ms;
    uint64_t received;
    bool has_delay;   // the drone sends delay_p50/p99/max (castor-main PR #15 and later)
    float delay_p50_ms, delay_p99_ms, delay_max_ms;
    int64_t got_us;   // ESP time it arrived
} zpub_link_t;
bool zpub_link(int i, zpub_link_t *out);
int zpub_peer_count(void);
const char *zpub_peer_name(int i);
const char *zpub_peer_ip(int i);
bool zpub_peer_up(int i);
bool zpub_streaming(void);   // poses went out in the last 0.5 s
bool zpub_enabled(void);     // pub on
bool zpub_test_source(void);
// One real pose (from mavfc.c): q = w, x, y, z; ENU; velocities in the body frame (FLU).
void zpub_publish(int64_t t_us, const double p[3], const double q[4], const double v_body[3], const double w[3]);
#ifdef __cplusplus
}
#endif
