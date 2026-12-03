#pragma once
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
void lora_start(void);
void lora_status(void);
bool lora_command(char *cmd, char *rest);
#ifdef __cplusplus
}
#endif
