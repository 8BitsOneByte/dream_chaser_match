#ifndef SPEED_CONTROL_H
#define SPEED_CONTROL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void SpeedControl_Init(void);
void SpeedControl_Stop(void);
void SpeedControl_ResetCounts(void);
bool SpeedControl_IsClosedLoop(void);
bool SpeedControl_HasFault(void);
bool SpeedControl_HasCalibration(void);
void SpeedControl_SetClosedLoop(bool enabled);

/* Returns true when a new encoder fault requires the caller to stop all wheels. */
bool SpeedControl_Update(const int16_t requested_rpm[4],
                         void (*set_power)(uint8_t, int16_t));
void SpeedControl_GetTiming(uint32_t *last_ms, uint32_t *max_ms, uint32_t *late);
int SpeedControl_FormatStatus(char *response, size_t capacity);

#endif
