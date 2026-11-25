#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>

void Chassis_Init(void);
void Chassis_Task(void);
void Chassis_StopNow(void);
void Chassis_HandleBluetooth(uint8_t command, uint8_t auto_mode);
void Chassis_CheckCommandTimeout(void);

#endif
