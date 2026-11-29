#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>

void Chassis_Init(void);
void Chassis_Task(void);
void Chassis_StopNow(void);
void Chassis_HandleBluetooth(uint8_t command, uint8_t auto_mode);
/* The vector axes use the same signs as the legacy F/L commands. */
void Chassis_DriveVector(int16_t forward_pc, int16_t left_pc, uint8_t auto_mode);
/* Absolute body-frame demand. Positive axes correspond to legacy F/L/Q. */
void Chassis_DriveBody(int16_t forward_pc, int16_t left_pc, int16_t turn_pc, uint8_t auto_mode);
void Chassis_SetGear(uint16_t rpm, uint8_t auto_mode);
void Chassis_CheckCommandTimeout(void);

#endif
