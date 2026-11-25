/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_serial.h"
#include "chassis.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim12;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
// 0：普通模式
// 1：迷宫自动模式
uint8_t gimbal_auto_mode = 0;

// 舵机数量
#define SERVO_COUNT 8

/* Electrical command envelope for exploratory calibration, NOT a verified
 * mechanical range. Test from 1500us in small steps and stop on a hard stop. */
#define SERVO_MIN_US         500U
#define SERVO_MAX_US        2500U
#define SERVO_STEP_US         10U
#define SERVO_REPORT_WAIT_MS 300U
#define SERVO_REPORT_BT        1U
#define SERVO_REPORT_PI        2U

/* A normal 3-wire servo does NOT return actual angle feedback. */
uint8_t servo_report_pending[SERVO_COUNT] = {0};
uint8_t servo_report_destination[SERVO_COUNT] = {0};
uint32_t servo_report_due_ms[SERVO_COUNT] = {0};
uint32_t servo_report_pi_due_ms[SERVO_COUNT] = {0};

// 当前选中的舵机，默认第一只
uint8_t servo_selected = 0;

// 是否启用舵机输出
uint8_t servo_enabled[8] = {0};

// 各路舵机当前脉宽
uint16_t servo_us[8] = {
    1500, 1500, 1500, 1500,
    1500, 1500, 1500, 1500
};

// 八路舵机对应的定时器
TIM_HandleTypeDef *servo_timer[8] = {
    &htim5, &htim5, &htim5, &htim5,
    &htim9, &htim9,
    &htim12, &htim12
};

// 八路舵机对应的PWM通道
const uint32_t servo_channel[8] = {
    TIM_CHANNEL_1,
    TIM_CHANNEL_2,
    TIM_CHANNEL_3,
    TIM_CHANNEL_4,

    TIM_CHANNEL_1,
    TIM_CHANNEL_2,

    TIM_CHANNEL_1,
    TIM_CHANNEL_2
};
/* ===== Raspberry Pi UART3 ===== */

#define PI_RX_SIZE 128

uint8_t pi_rx_byte = 0;

volatile uint8_t pi_rx_buffer[PI_RX_SIZE];

volatile uint8_t pi_rx_head = 0;
volatile uint8_t pi_rx_tail = 0;
static volatile uint8_t pi_rx_corrupt;

#define PI_HEARTBEAT_TIMEOUT_MS 3000U
uint32_t pi_mode_enter_ms = 0;
uint32_t pi_heartbeat_last_ms = 0;
uint8_t pi_heartbeat_seen = 0;
uint8_t pi_heartbeat_lost = 0;


/* ===== Gimbal Servo 7 & 8 ===== */

// The two gimbal servos share the general exploratory command envelope.
#define GIMBAL7_MIN_US SERVO_MIN_US
#define GIMBAL7_MAX_US SERVO_MAX_US

#define GIMBAL8_MIN_US SERVO_MIN_US
#define GIMBAL8_MAX_US SERVO_MAX_US

// 云台目标脉宽
uint16_t gimbal_target[2] = {1500, 1500};

// 是否已经收到第一条有效云台命令
uint8_t gimbal_started = 0;

// 上一次更新舵机位置的时间
uint32_t gimbal_last_update = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_UART4_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM8_Init(void);
static void MX_UART5_Init(void);
static void MX_TIM9_Init(void);
static void MX_TIM12_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* One producer in the main loop, one consumer in the UART5 TX-complete ISR.
 * A whole diagnostic or acknowledgement is enqueued or rejected as one line. */
#define BT_TX_CAPACITY 512U
#define BT_RX_CAPACITY 64U
static uint8_t bt_tx[BT_TX_CAPACITY], bt_rx[BT_RX_CAPACITY], bt_rx_byte;
static uint16_t bt_tx_head;
static volatile uint16_t bt_tx_tail, bt_tx_active;
static uint8_t bt_tx_overflow;
static uint32_t bt_tx_dropped;
static volatile uint8_t bt_rx_head, bt_rx_tail, bt_rx_overflow;

static uint16_t Bt_Free(void)
{
    return (uint16_t)((bt_tx_tail + BT_TX_CAPACITY - 1U - bt_tx_head) % BT_TX_CAPACITY);
}

static uint8_t Bt_TrySend(const uint8_t *data, uint16_t length)
{
    if (length > Bt_Free()) return 0;
    uint16_t first = (uint16_t)(BT_TX_CAPACITY - bt_tx_head);
    if (first > length) first = length;
    memcpy(bt_tx + bt_tx_head, data, first);
    memcpy(bt_tx, data + first, length - first);
    bt_tx_head = (uint16_t)((bt_tx_head + length) % BT_TX_CAPACITY);
    return 1;
}

/* Chassis telemetry and gimbal replies share the same UART5 TX queue. */
HAL_StatusTypeDef AppSerial_Send(UART_HandleTypeDef *uart, const uint8_t *data,
                                uint16_t length)
{
    if (uart != &huart5 || !data || !length) return HAL_ERROR;
    if (Bt_TrySend(data, length)) return HAL_OK;
    ++bt_tx_dropped;
    bt_tx_overflow = 1;
    return HAL_BUSY;
}

uint32_t AppSerial_Dropped(void)
{
    return bt_tx_dropped;
}

static void Bt_Send(const uint8_t *data, uint16_t length)
{
    (void)AppSerial_Send(&huart5, data, length);
}

void AppSerial_Task(void)
{
    if (bt_tx_active) return;
    uint16_t tail = bt_tx_tail;
    if (tail == bt_tx_head && bt_tx_overflow) {
        bt_tx_overflow = 0;
        Bt_Send((const uint8_t *)"ERR BT BACKLOG\r\n", 16);
    }
    if (tail == bt_tx_head) return;
    uint16_t length = bt_tx_head > tail ? (uint16_t)(bt_tx_head - tail)
                                       : (uint16_t)(BT_TX_CAPACITY - tail);
    bt_tx_active = length;
    if (HAL_UART_Transmit_IT(&huart5, bt_tx + tail, length) != HAL_OK)
        bt_tx_active = 0;
}

static uint32_t start_check_sequence, start_check_ms;
static char start_check_tag[9];
static uint8_t start_check_pending, start_wait_sent;
static const char *start_check_result;

static uint8_t StartCheck_Report(const char *status)
{
    char reply[40];
    int len = snprintf(reply, sizeof(reply), "START,%s,%s\r\n", start_check_tag, status);
    return len > 0 && len < (int)sizeof(reply) && Bt_TrySend((const uint8_t *)reply, (uint16_t)len);
}

static void StartCheck_Request(const char *tag)
{
    if (start_check_pending) return;
    if (tag) memcpy(start_check_tag, tag, sizeof(start_check_tag));
    else snprintf(start_check_tag, sizeof(start_check_tag), "%08lX",
                  (unsigned long)(++start_check_sequence & 0x7FFFFFFFU));
    start_check_ms = HAL_GetTick();
    start_check_pending = 1;
    start_wait_sent = 0;
    start_check_result = NULL;
}

/* A terminal sends one K. A GUI supplies its own nonce so a delayed complete
 * WAIT/result pair cannot satisfy a later click. All bytes of the GUI frame
 * are ignored by legacy single-character firmware, including its servo parser. */
static uint8_t StartCheck_BtByte(uint8_t ch)
{
    static char nonce[9];
    static uint8_t next = 8;
    if (ch == '?') { next = 0; return 1; }
    if (next < 8 && ch >= 'a' && ch <= 'p') {
        nonce[next++] = "0123456789ABCDEF"[ch - 'a'];
        if (next == 8 && nonce[0] >= '8') StartCheck_Request(nonce);
        return 1;
    }
    next = 8;
    if (ch != 'K') return 0;
    StartCheck_Request(NULL);
    return 1;
}

static void StartCheck_Reply(const char *frame)
{
    if (!start_check_pending || !start_wait_sent || start_check_result || strlen(frame) < 13U ||
        memcmp(frame + 3, start_check_tag, 8) != 0 || frame[11] != ',') return;
    const char *status = frame + 12;
    static const char *const allowed[] = {"IN","OUT","EDGE","NO_BOARD","NO_LASER","STALE","CHANGED","TIMEOUT"};
    for (unsigned i = 0; i < sizeof(allowed)/sizeof(allowed[0]); ++i) {
        if (strcmp(status, allowed[i]) == 0) {
            start_check_result = allowed[i];
            return;
        }
    }
}

static void StartCheck_Update(void)
{
    if (!start_check_pending) return;
    if ((uint32_t)(HAL_GetTick() - start_check_ms) >= 2000U)
        start_check_result = "TIMEOUT";
    /* At 9600 baud, 96 bytes add 100 ms. Start with a drained link, and
     * downgrade positional results if congestion prevents prompt delivery. */
    if (!start_wait_sent) {
        if (Bt_Free() < BT_TX_CAPACITY - 96U || !StartCheck_Report("WAIT")) return;
        start_wait_sent = 1;
        if (!start_check_result) {
            char request[24];
            int len = snprintf(request, sizeof(request), "CHECK_START,%s\n", start_check_tag);
            if (HAL_UART_Transmit(&huart3, (uint8_t *)request, (uint16_t)len, 20) != HAL_OK)
                start_check_result = "TIMEOUT";
        }
    }
    if (start_check_result) {
        if (Bt_Free() < BT_TX_CAPACITY - 96U &&
            (!strcmp(start_check_result, "IN") || !strcmp(start_check_result, "OUT")
                                               || !strcmp(start_check_result, "EDGE")))
            start_check_result = "STALE";
        if (StartCheck_Report(start_check_result)) start_check_pending = 0;
    }
}

/* Report the commanded PWM after the final commanded change has settled.
 * This is NOT a measurement of physical angle or actual motion completion. */
void Servo_QueueReport(uint8_t id, uint8_t destination)
{
    if (id >= SERVO_COUNT)
    {
        return;
    }

    servo_report_pending[id] = 1;
    servo_report_destination[id] = destination;
    uint32_t now = HAL_GetTick();
    servo_report_due_ms[id] = now + SERVO_REPORT_WAIT_MS;
    servo_report_pi_due_ms[id] = now + 20U;
}

void Servo_ReportUpdate(void)
{
    uint32_t now = HAL_GetTick();

    for (uint8_t id = 0; id < SERVO_COUNT; id++)
    {
        if (!servo_report_pending[id]) continue;
        if (id >= 6 && gimbal_auto_mode && gimbal_started &&
            servo_us[id] != gimbal_target[id - 6]) continue;

        uint8_t pending = servo_report_destination[id];
        char reply[40];
        int len;
        if ((pending & SERVO_REPORT_PI) && (int32_t)(now - servo_report_pi_due_ms[id]) >= 0) {
            /* CCR has reached the final target and had a PWM period to latch.
             * The camera remains the source of actual physical position. */
            len = snprintf(reply, sizeof(reply), "PWM_SET,%u,%u\n",
                           (unsigned)(id + 1), (unsigned)servo_us[id]);
            if (HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)len, 30) == HAL_OK)
                servo_report_destination[id] &= (uint8_t)~SERVO_REPORT_PI;
        }
        if ((pending & SERVO_REPORT_BT) && (int32_t)(now - servo_report_due_ms[id]) >= 0) {
            len = snprintf(reply, sizeof(reply), "PWM_SET,%u,%u\r\n",
                           (unsigned)(id + 1), (unsigned)servo_us[id]);
            if (Bt_Free() >= len + 96) {
                Bt_Send((const uint8_t *)reply, (uint16_t)len);
                servo_report_destination[id] &= (uint8_t)~SERVO_REPORT_BT;
            }
        }
        if (pending == servo_report_destination[id]) continue;
        servo_report_pending[id] = servo_report_destination[id] != 0;
        /* Send no more than one servo report per main-loop iteration. */
        return;
    }
}

/* Supported heartbeat frames: PING\n, HB\n, or HB,<decimal-seq>\n. */
uint8_t Pi_IsHeartbeatFrame(const char *frame, uint8_t length)
{
    if (strcmp(frame, "PING") == 0 || strcmp(frame, "HB") == 0)
    {
        return 1;
    }

    if (length < 4 || frame[0] != 'H' ||
        frame[1] != 'B' || frame[2] != ',')
    {
        return 0;
    }

    for (uint8_t i = 3; i < length; i++)
    {
        if (frame[i] < '0' || frame[i] > '9')
        {
            return 0;
        }
    }

    return 1;
}

/* Only the main loop consumes RX. The ISR may append after this snapshot,
 * but cannot reuse any of these slots until the main loop consumes them. */
static void Bt_DiscardQueuedMotion(void)
{
    uint8_t end = bt_rx_head;
    uint8_t selected = servo_selected;
    for (uint8_t i = bt_rx_tail; i != end; i = (uint8_t)((i + 1U) % BT_RX_CAPACITY)) {
        switch (bt_rx[i]) {
        case 'F': case 'B': case 'L': case 'R': case 'Q': case 'E':
            bt_rx[i] = 0;
            break;
        case 'C': case '+': case '-': case 'Z':
            if (selected >= 6U) bt_rx[i] = 0;
            break;
        default:
            if (bt_rx[i] >= '1' && bt_rx[i] <= '8') selected = bt_rx[i] - '1';
        }
    }
}

/* Hold the last commanded PWM; only explicit mode re-entry clears the latch. */
void Pi_Hold(void)
{
    Chassis_StopNow();
    Bt_DiscardQueuedMotion();
    gimbal_started = 0;
    gimbal_target[0] = servo_us[6];
    gimbal_target[1] = servo_us[7];
    servo_report_pending[6] = 0;
    servo_report_pending[7] = 0;
    pi_heartbeat_lost = 1;
}

void Pi_SetMode(uint8_t enabled)
{
    Chassis_StopNow();
    gimbal_started = 0;
    gimbal_target[0] = servo_us[6];
    gimbal_target[1] = servo_us[7];
    servo_report_pending[6] = servo_report_pending[7] = 0;
    gimbal_auto_mode = enabled;
    pi_mode_enter_ms = HAL_GetTick();
    pi_heartbeat_seen = 0;
    pi_heartbeat_lost = 0;
    const char *reply = enabled ? "MODE,MAZE\n" : "MODE,MANUAL\n";
    HAL_UART_Transmit(&huart3, (uint8_t *)reply, strlen(reply), 30);
}

void Pi_HeartbeatUpdate(void)
{
    if (!gimbal_auto_mode || pi_heartbeat_lost) return;
    uint32_t reference = pi_heartbeat_seen ? pi_heartbeat_last_ms : pi_mode_enter_ms;
    if ((uint32_t)(HAL_GetTick() - reference) >= PI_HEARTBEAT_TIMEOUT_MS)
    {
        Pi_Hold();
        const char *fault = "FAULT HEARTBEAT\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)fault, strlen(fault), 30);
        Bt_Send((uint8_t *)"PI LINK LOST\r\n", 14);
    }
}

void Gimbal_Update(void)
{
    Pi_HeartbeatUpdate();
    if (!gimbal_auto_mode || !gimbal_started || pi_heartbeat_lost || !pi_heartbeat_seen)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    // 每20ms更新一次
    if (now - gimbal_last_update < 20)
    {
        return;
    }

    gimbal_last_update = now;

    for (int i = 0; i < 2; i++)
    {
        int servo_index = 6 + i;

        uint16_t current = servo_us[servo_index];
        uint16_t previous = current;
        uint16_t target  = gimbal_target[i];

        // 每次最多改变10us
        if (current < target)
        {
            uint16_t step = target - current;

            if (step > 10)
            {
                step = 10;
            }

            current += step;
        }
        else if (current > target)
        {
            uint16_t step = current - target;

            if (step > 10)
            {
                step = 10;
            }

            current -= step;
        }

        servo_us[servo_index] = current;

        /* Let the last PWM change settle before announcing PWM_SET. */
        if (current != previous && servo_report_pending[servo_index])
        {
            servo_report_due_ms[servo_index] = now + SERVO_REPORT_WAIT_MS;
            servo_report_pi_due_ms[servo_index] = now + 20U;
        }

        __HAL_TIM_SET_COMPARE(
            servo_timer[servo_index],
            servo_channel[servo_index],
            current
        );
    }
}

void Gimbal_ProcessCommand(void)
{
    static char frame[32];
    static uint8_t index = 0;
    static uint8_t discard = 0;

    // 逐字节读取USART3接收缓冲区
    while (pi_rx_corrupt || pi_rx_tail != pi_rx_head)
    {
        if (pi_rx_corrupt) {
            __disable_irq();
            pi_rx_tail = pi_rx_head;
            pi_rx_corrupt = 0;
            __enable_irq();
            index = 0;
            discard = 1;  /* Only resume after an intact newline. */
            continue;
        }
        uint8_t ch = pi_rx_buffer[pi_rx_tail];

        pi_rx_tail =
            (uint8_t)((pi_rx_tail + 1) % PI_RX_SIZE);

        // 收到换行符，说明一条指令结束
        if (ch == '\n')
        {
            if (!discard)
            {
                frame[index] = '\0';
                Pi_HeartbeatUpdate();

                /* Echo the complete heartbeat back on the SAME USART3. */
                if (Pi_IsHeartbeatFrame(frame, index))
                {
                    frame[index] = '\n';
                    HAL_StatusTypeDef echo_status =
                        HAL_UART_Transmit(&huart3, (uint8_t *)frame,
                                          (uint16_t)(index + 1), 30);
                    frame[index] = '\0';

                    if (echo_status == HAL_OK)
                    {
                        pi_heartbeat_last_ms = HAL_GetTick();
                        pi_heartbeat_seen = 1;
                        /* A heartbeat never clears a latched fault. */

                        /* The operator sees a heartbeat on HC-05 every second. */
                        if (gimbal_auto_mode && Bt_Free() >= 144U)
                        {
                            char status[48];
                            int len = snprintf(status, sizeof(status),
                                               "PI OK %s\r\n", frame);
                            if (len > 0 && len < (int)sizeof(status))
                            {
                                Bt_Send((uint8_t *)status, (uint16_t)len);
                            }
                        }
                    }
                }
                else if (strncmp(frame, "ST,", 3) == 0) { StartCheck_Reply(frame); }
                else if (strcmp(frame, "VERSION") == 0)
                {
                    const char *reply = "VERSION,ELECTRICAL_SAFE_1\n";
                    HAL_UART_Transmit(&huart3, (uint8_t *)reply, strlen(reply), 30);
                }
                else if (strcmp(frame, "STOP") == 0)
                {
                    Pi_Hold();
                    HAL_UART_Transmit(&huart3, (uint8_t *)"OK STOP\n", 8, 30);
                }
                else if (strcmp(frame, "MODE,MAZE") == 0) {
                    Bt_DiscardQueuedMotion();
                    Pi_SetMode(1);
                }
                else if (strcmp(frame, "MODE,MANUAL") == 0) {
                    Bt_DiscardQueuedMotion();
                    Pi_SetMode(0);
                }
                else if (strcmp(frame, "STATUS") == 0)
                {
                    char reply[80];
                    int n = snprintf(reply, sizeof(reply), "STATE,%u,%u,%u,%u,%u,%u,%u\n",
                        gimbal_auto_mode, pi_heartbeat_lost, pi_heartbeat_seen,
                        servo_us[6], servo_us[7], servo_enabled[6], servo_enabled[7]);
                    HAL_UART_Transmit(&huart3, (uint8_t *)reply, n, 30);
                }
                else if (strcmp(frame, "LIMITS") == 0)
                {
                    const char *reply = "LIMITS,500,2500,500,2500,1000,3000\n";
                    HAL_UART_Transmit(&huart3, (uint8_t *)reply, strlen(reply), 30);
                }
                else if (frame[0] == 'G' && (!gimbal_auto_mode || pi_heartbeat_lost || !pi_heartbeat_seen))
                {
                    const char *reply = "ERR NOT_READY\n";
                    HAL_UART_Transmit(&huart3, (uint8_t *)reply, strlen(reply), 30);
                }
                /* Gimbal commands only run with a live, explicitly armed session. */
                else if (gimbal_auto_mode && !pi_heartbeat_lost && pi_heartbeat_seen)
                {
                    int p7, p8;
                    char extra;

                    if (sscanf(frame, "G,%d,%d%c", &p7, &p8, &extra) == 2)
                    {
                        if (p7 >= GIMBAL7_MIN_US &&
                            p7 <= GIMBAL7_MAX_US &&
                            p8 >= GIMBAL8_MIN_US &&
                            p8 <= GIMBAL8_MAX_US)
                        {
                            uint8_t changed = !gimbal_started ||
                                gimbal_target[0] != (uint16_t)p7 ||
                                gimbal_target[1] != (uint16_t)p8;

                            gimbal_target[0] = (uint16_t)p7;
                            gimbal_target[1] = (uint16_t)p8;

                            if (!gimbal_started)
                            {
                                /* Enable disconnected servos at neutral first;
                                   do not jump immediately to an extreme. */
                                if (!servo_enabled[6])
                                {
                                    servo_us[6] = 1500;
                                    servo_enabled[6] = 1;
                                    __HAL_TIM_SET_COMPARE(
                                        &htim12, TIM_CHANNEL_1, servo_us[6]);
                                }

                                if (!servo_enabled[7])
                                {
                                    servo_us[7] = 1500;
                                    servo_enabled[7] = 1;
                                    __HAL_TIM_SET_COMPARE(
                                        &htim12, TIM_CHANNEL_2, servo_us[7]);
                                }

                                gimbal_started = 1;
                                gimbal_last_update = HAL_GetTick();
                            }

                            /* Repeated identical G commands don't postpone
                               completion reports indefinitely. */
                            if (changed)
                            {
                                Servo_QueueReport(6, SERVO_REPORT_PI | SERVO_REPORT_BT);
                                Servo_QueueReport(7, SERVO_REPORT_PI | SERVO_REPORT_BT);
                            }

                            HAL_UART_Transmit(&huart3,
                                              (uint8_t *)"OK G\n", 5, 20);
                        }
                        else
                        {
                            HAL_UART_Transmit(&huart3,
                                              (uint8_t *)"ERR RANGE\n", 10, 20);
                        }
                    }
                }
            }

            // 清空当前帧，准备接收下一条
            index = 0;
            discard = 0;
        }
        else if (ch != '\r' && !discard)
        {
            if (index < sizeof(frame) - 1)
            {
                frame[index++] = (char)ch;
            }
            else
            {
                // 指令太长，丢弃当前整帧
                discard = 1;
            }
        }
    }
}
static void Match_HandleBluetooth(uint8_t command)
{
    if (StartCheck_BtByte(command)) return;
    switch (command) {
    case 'M':
        Pi_SetMode(1);
        Bt_Send((const uint8_t *)"MAZE ON\r\n", 9);
        return;
    case 'N':
        Pi_SetMode(0);
        Bt_Send((const uint8_t *)"MAZE OFF\r\n", 10);
        return;
    case 'S':
        if (gimbal_auto_mode) Pi_Hold();  /* Holds both the gimbal and the chassis. */
        else Chassis_StopNow();
        Bt_Send((const uint8_t *)"OK S\r\n", 6);
        return;
    }

    if (command >= '1' && command <= '8') {
        servo_selected = command - '1';
        Bt_Send((const uint8_t *)"SELECTED\r\n", 10);
        return;
    }
    if (command != 'C' && command != '+' && command != '-' && command != 'Z') {
        Chassis_HandleBluetooth(command, gimbal_auto_mode);
        return;
    }
    if (gimbal_auto_mode && servo_selected >= 6) return;

    uint8_t id = servo_selected;
    if (command == 'Z') {
        __HAL_TIM_SET_COMPARE(servo_timer[id], servo_channel[id], 0);
        servo_enabled[id] = 0;
        servo_report_pending[id] = 0;
        Bt_Send((const uint8_t *)"SERVO OFF\r\n", 11);
        return;
    }
    if (command == 'C') {
        servo_us[id] = 1500;
        servo_enabled[id] = 1;
    } else {
        if (!servo_enabled[id]) return;
        int next = servo_us[id] + (command == '+' ? (int)SERVO_STEP_US : -(int)SERVO_STEP_US);
        if (next < (int)SERVO_MIN_US) next = SERVO_MIN_US;
        if (next > (int)SERVO_MAX_US) next = SERVO_MAX_US;
        if (servo_us[id] == next) return;
        servo_us[id] = (uint16_t)next;
    }
    __HAL_TIM_SET_COMPARE(servo_timer[id], servo_channel[id], servo_us[id]);
    Servo_QueueReport(id, SERVO_REPORT_BT);
    if (command == 'C') Bt_Send((const uint8_t *)"SERVO ON\r\n", 10);
}

static void Match_ProcessBluetooth(void)
{
    uint8_t command = 0;
    __disable_irq();
    uint8_t overflow = bt_rx_overflow;
    if (overflow) {
        bt_rx_tail = bt_rx_head;
        bt_rx_overflow = 0;
    } else if (bt_rx_tail != bt_rx_head) {
        command = bt_rx[bt_rx_tail];
        bt_rx_tail = (uint8_t)((bt_rx_tail + 1U) % BT_RX_CAPACITY);
    }
    __enable_irq();
    if (overflow) {
        Chassis_StopNow();
        Bt_Send((const uint8_t *)"ERR BT RX\r\n", 11);
    } else if (command) {
        Match_HandleBluetooth(command);
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_UART4_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_UART5_Init();
  MX_TIM9_Init();
  MX_TIM12_Init();
  /* USER CODE BEGIN 2 */
  Chassis_Init();

// 初始化并启动八路舵机PWM
for (int i = 0; i < SERVO_COUNT; i++)
{
    // 初始脉宽为0，暂不使能舵机
    __HAL_TIM_SET_COMPARE(
        servo_timer[i],
        servo_channel[i],
        0
    );

    // 启动对应PWM通道
    if (HAL_TIM_PWM_Start(
            servo_timer[i],
            servo_channel[i]) != HAL_OK)
    {
        Error_Handler();
    }
}

// 启动USART3中断接收
if (HAL_UART_Receive_IT(
        &huart3,
        &pi_rx_byte,
        1
    ) != HAL_OK)
{
    Error_Handler();
}

  if (HAL_UART_Receive_IT(&huart5, &bt_rx_byte, 1) != HAL_OK) Error_Handler();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Chassis_CheckCommandTimeout();
    Pi_HeartbeatUpdate();
    Gimbal_ProcessCommand();
    Gimbal_Update();
    Servo_ReportUpdate();
    Pi_HeartbeatUpdate();
    Match_ProcessBluetooth();
    Chassis_Task();
    StartCheck_Update();
    AppSerial_Task();
  }
  /* USER CODE END 3 */
}


/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 15;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 19999;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 799;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_DISABLE_OCxPRELOAD(&htim8, TIM_CHANNEL_1);
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief TIM9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM9_Init 1 */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 15;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 19999;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */
  HAL_TIM_MspPostInit(&htim9);

}

/**
  * @brief TIM12 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM12_Init(void)
{

  /* USER CODE BEGIN TIM12_Init 0 */

  /* USER CODE END TIM12_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM12_Init 1 */

  /* USER CODE END TIM12_Init 1 */
  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 15;
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 19999;
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM12_Init 2 */

  /* USER CODE END TIM12_Init 2 */
  HAL_TIM_MspPostInit(&htim12);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief UART5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 9600;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, MOTOR_DIN2_Pin|MOTOR_CIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, MOTOR_BIN2_Pin|MOTOR_AIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : MOTOR_DIN2_Pin MOTOR_CIN2_Pin */
  GPIO_InitStruct.Pin = MOTOR_DIN2_Pin|MOTOR_CIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : MOTOR_BIN2_Pin MOTOR_AIN2_Pin */
  GPIO_InitStruct.Pin = MOTOR_BIN2_Pin|MOTOR_AIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5) {
        bt_tx_tail = (uint16_t)((bt_tx_tail + bt_tx_active) % BT_TX_CAPACITY);
        bt_tx_active = 0;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5) {
        bt_rx_overflow = 1;
        if (huart->RxState == HAL_UART_STATE_READY)
            HAL_UART_Receive_IT(&huart5, &bt_rx_byte, 1);
    } else if (huart->Instance == USART3) {
        pi_rx_corrupt = 1;
        if (huart->RxState == HAL_UART_STATE_READY)
            HAL_UART_Receive_IT(&huart3, &pi_rx_byte, 1);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5) {
        uint8_t next = (uint8_t)((bt_rx_head + 1U) % BT_RX_CAPACITY);
        if (huart->ErrorCode || next == bt_rx_tail) bt_rx_overflow = 1;
        else {
            bt_rx[bt_rx_head] = bt_rx_byte;
            bt_rx_head = next;
        }
        HAL_UART_Receive_IT(&huart5, &bt_rx_byte, 1);
        return;
    }
    if (huart->Instance == USART3)
    {
        uint8_t next =
            (uint8_t)((pi_rx_head + 1) % PI_RX_SIZE);

        // 缓冲区没满，保存新收到的字节
        if (huart->ErrorCode || next == pi_rx_tail) {
            pi_rx_corrupt = 1;
        } else {
            pi_rx_buffer[pi_rx_head] = pi_rx_byte;
            pi_rx_head = next;
        }

        // 继续接收下一个字节
        HAL_UART_Receive_IT(
            &huart3,
            &pi_rx_byte,
            1
        );
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
