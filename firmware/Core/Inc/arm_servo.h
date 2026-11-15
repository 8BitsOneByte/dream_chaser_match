#ifndef ARM_SERVO_H
#define ARM_SERVO_H

#include "stm32f4xx_hal.h"

/*
 * Joint assignment (1-based):
 *   1: arm joint 1 (TIM5_CH1, PA0)
 *   2: arm joint 2 (TIM5_CH2, PA1)
 *   3: arm joint 3 (TIM5_CH3, PA2)
 *   4: gripper rotation (TIM5_CH4, PA3)
 *   5: gripper opening (TIM9_CH1, PE5)
 *
 * These limits are conservative *test* limits, NOT proven safe angles.
 * Test with linkages unloaded, then calibrate per joint before widening.
 */
#define ARM_SERVO_MIN_US         1400U
#define ARM_SERVO_MAX_US         1600U
#define ARM_SERVO_START_US       1500U
#define ARM_SERVO_STEP_US          10U
#define ARM_SERVO_UPDATE_MS       20U

/*
 * Call after MX_TIM5_Init(), MX_TIM9_Init(), all three UART initializers.
 * All five PWM outputs start disabled (CCR=0).
 * UART4, USART3 and UART5 global IRQs must be enabled in CubeMX.
 */
HAL_StatusTypeDef ArmServo_Init(TIM_HandleTypeDef *tim5,
                               TIM_HandleTypeDef *tim9,
                               UART_HandleTypeDef *uart_usb,
                               UART_HandleTypeDef *uart_pi,
                               UART_HandleTypeDef *uart_bt);

/* Call continuously in while(1); never in an interrupt. */
void ArmServo_Task(void);

/* This module owns HAL_UART_RxCpltCallback and HAL_UART_ErrorCallback. */

#endif /* ARM_SERVO_H */
