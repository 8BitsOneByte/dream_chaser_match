#ifndef APP_SERIAL_H
#define APP_SERIAL_H

#include "stm32f4xx_hal.h"

/* Main-loop API. Copies the complete message and returns HAL_BUSY if full. */
HAL_StatusTypeDef AppSerial_Send(UART_HandleTypeDef *uart, const uint8_t *data,
                               uint16_t length);
void AppSerial_Task(void);
uint32_t AppSerial_Dropped(void);

#endif
