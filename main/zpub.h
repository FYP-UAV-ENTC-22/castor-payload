#pragma once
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
    int64_t got_us;   // ESP time it arrived
} zpub_link_t;
bool zpub_link(int i, zpub_link_t *out);
int zpub_peer_count(void);
const char *zpub_peer_name(int i);
