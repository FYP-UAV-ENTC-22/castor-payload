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
typedef struct {
    uint32_t robot_id;
    uint8_t state, reason;   // castor_interfaces/RaptorState values
    uint16_t laps;
    int64_t got_us;
} zpub_raptor_t;
bool zpub_raptor(int i, zpub_raptor_t *out);
// The app's RAPTOR switches (bit 0 = drone 1) as they came over LoRa, with the app's sequence number.
void zpub_raptor_switch(uint8_t mask, uint8_t seq);
bool zpub_raptor_forwarding(uint8_t *mask, uint8_t *seq);   // false: nothing from the app for 3 s
// TEMPORARY (feat/flight-tests): the app's flight tests (castor-main castor_supervisor flight_test).
typedef struct {
    uint8_t state, reason, test, seq_done, mode;   // castor_interfaces/FlightTestState
    uint16_t datum_id;
    int16_t z_error_cm;
    bool map_ok, armed, settled;
    float height;                                  // m above its take-off point
    int64_t got_us;
} zpub_test_t;
bool zpub_test(int i, zpub_test_t *out);           // false: no report from Pi i in the last 1.5 s
// An 0xCD frame's fields: passed on to every drone as /team/test, 4 times 0.5 s apart.
// false: not a valid command (nothing sent).
bool zpub_test_command(uint8_t seq, uint8_t cmd, uint8_t mask, uint8_t a, uint8_t b, uint8_t c);
uint8_t zpub_test_seq(void);                       // the last one taken
// The datum (0xCE): kept in NVS, sent to every drone as /team/datum once a second.
void zpub_datum_set(uint16_t id, int32_t lat_e7, int32_t lon_e7, int32_t alt_mm);
uint16_t zpub_datum_id(void);                      // 0: none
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
