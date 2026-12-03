#pragma once
#ifdef __cplusplus
extern "C" {
#endif
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
void timesync_start(void);
bool timesync_valid(void);
bool timesync_real(void);
bool timesync_from_gps(void);   // set from the laptop or GPS, not the ESP's own clock
int64_t timesync_unix_us(void);
void timesync_set_unix_us(int64_t us, const char *src);
void timesync_status(void);
bool timesync_command(char *cmd, char *rest);
#ifdef __cplusplus
}
#endif
