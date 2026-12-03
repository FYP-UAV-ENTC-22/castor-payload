#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
void timesync_start(void);
bool timesync_valid(void);
int64_t timesync_unix_us(void);
void timesync_set_unix_us(int64_t us, const char *src);
void timesync_status(void);
bool timesync_command(char *cmd, char *rest);
