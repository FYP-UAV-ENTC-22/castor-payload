#pragma once
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
void mavfc_start(void);
void mavfc_status(void);
bool mavfc_command(char *cmd, char *rest);
bool mavfc_heard(void);       // FC heartbeat in the last 3 s
bool mavfc_pose_live(void);
bool mavfc_armed(void);   // FC local position in the last 0.5 s
#ifdef __cplusplus
}
#endif
