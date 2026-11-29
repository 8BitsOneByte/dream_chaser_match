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
#include "servo_pwm.h"
#include "trajectory.h"
#include <stdio.h>
#include <stdlib.h>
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

#define SERVO4_HOME_US 1300U
static const uint16_t servo_restore_us[SERVO_COUNT] = {
    1650, 1500, 530, SERVO4_HOME_US, 1070, 1800, 2100, 2100
};

// 各路舵机当前脉宽
uint16_t servo_us[8] = {
    1500, 1500, 1500, SERVO4_HOME_US,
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

/* Monotonic counters distinguish bytes on either side of an urgent STOP. */
static volatile uint32_t pi_rx_head, pi_rx_tail;
static volatile uint32_t pi_stop_count, pi_stop_end, pi_stop_bt_end;
static uint32_t pi_stops_held, pi_stops_replied, pi_stale_until;
static uint8_t pi_cancel_old_motion, pi_stop_match;
static volatile uint8_t pi_rx_corrupt;

#define PI_HEARTBEAT_TIMEOUT_MS 3000U
uint32_t pi_mode_enter_ms = 0;
uint32_t pi_heartbeat_last_ms = 0;
uint8_t pi_heartbeat_seen = 0;
uint8_t pi_heartbeat_lost = 0;


/* ===== Gimbal Servo 7 & 8 ===== */

// 云台目标脉宽
uint16_t gimbal_target[2] = {1500, 1500};
/* Both axes use the same fraction step/steps of a segment in pulse space. */
#define GIMBAL_MAX_STEP_US 10U
#define GIMBAL_TICK_MS 20U
static uint16_t gimbal_origin[2], gimbal_step, gimbal_steps;
static Trajectory trajectory;
static uint8_t gimbal_latch_mask;
typedef struct {
    uint16_t pulse[2];
    uint8_t enabled;
} GimbalOutput;
static GimbalOutput gimbal_preload = {{1500,1500}, 0}, gimbal_previous = {{1500,1500}, 0};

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
#define MAZE_REPLY_DIGITS 27U
#define BT_C_WAIT_MS    50U
static uint8_t bt_tx[BT_TX_CAPACITY], bt_rx[BT_RX_CAPACITY], bt_rx_byte;
/* Use wire arrival time even when the main loop has queued bytes to drain. */
static uint32_t bt_rx_ms[BT_RX_CAPACITY];
static uint8_t bt_c_pending, maze_collecting;
static uint32_t bt_c_ms;
/* Multi-byte phone commands use a..p for hex digits. On older releases every
 * byte of these packets is a no-op, even if a connection breaks mid-frame. */
static uint8_t bt_frame_type, bt_frame_remaining;
static uint32_t bt_frame_payload, bt_frame_start_ms;
static uint16_t bt_tx_head;
static volatile uint16_t bt_tx_tail, bt_tx_active;
static uint8_t bt_tx_overflow;
static uint32_t bt_tx_dropped;
static volatile uint32_t bt_rx_head, bt_rx_tail;
static volatile uint8_t bt_rx_overflow;

/* '|' is a priority operator release; only an explicit '%' can clear it. */
#define SERVO_STOP_REARM_MS 1000U
static uint8_t servo_stop_locked;
static uint32_t servo_stop_since;
static volatile uint8_t servo_stop_requested;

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

/* The main loop owns all replies. An interrupt only marks the active whole
 * line complete; its storage stays immutable until the foreground retires it. */
#define PI_TX_SLOTS 8U
typedef struct {
    char data[40];
    uint8_t length;
    uint8_t heartbeat;
    uint32_t generation;
} PiTxLine;
static PiTxLine pi_tx[PI_TX_SLOTS];
static uint8_t pi_tx_head, pi_tx_tail;
static volatile uint8_t pi_tx_active, pi_tx_done;
static volatile uint32_t pi_tx_done_ms;
static uint32_t pi_session;
static uint8_t pi_fault_rx, pi_fault_tx, pi_fault_heartbeat;

static uint8_t Pi_TxFree(void)
{
    return (uint8_t)((pi_tx_tail + PI_TX_SLOTS - 1U - pi_tx_head) % PI_TX_SLOTS);
}

static uint8_t Pi_Queue(const char *line, uint8_t heartbeat)
{
    size_t length = strlen(line);
    if (!Pi_TxFree() || !length || length >= sizeof(pi_tx[0].data)) return 0;
    PiTxLine *slot = &pi_tx[pi_tx_head];
    memcpy(slot->data, line, length + 1U);
    slot->length = (uint8_t)length;
    slot->heartbeat = heartbeat;
    slot->generation = pi_session;
    pi_tx_head = (uint8_t)((pi_tx_head + 1U) % PI_TX_SLOTS);
    return 1;
}

static void Pi_RetireTransmission(void)
{
    if (pi_tx_done) {
        PiTxLine *sent = &pi_tx[pi_tx_tail];
        uint32_t reference = pi_heartbeat_seen ? pi_heartbeat_last_ms : pi_mode_enter_ms;
        if (sent->heartbeat && sent->generation == pi_session &&
            (!gimbal_auto_mode || (!pi_heartbeat_lost &&
             pi_tx_done_ms - reference < PI_HEARTBEAT_TIMEOUT_MS))) {
            pi_heartbeat_last_ms = pi_tx_done_ms;
            pi_heartbeat_seen = 1;
            if (gimbal_auto_mode && Bt_Free() >= 144U) {
                char notice[48];
                int n = snprintf(notice, sizeof(notice), "PI OK %.*s\r\n",
                                 sent->length - 1, sent->data);
                Bt_Send((uint8_t *)notice, (uint16_t)n);
            }
        }
        pi_tx_tail = (uint8_t)((pi_tx_tail + 1U) % PI_TX_SLOTS);
        pi_tx_done = pi_tx_active = 0;
    }
}

static void Pi_TxTask(void)
{
    Pi_RetireTransmission();
    if (pi_stops_replied != pi_stops_held && Pi_Queue("OK STOP\n", 0)) ++pi_stops_replied;
    if (pi_fault_rx && Pi_Queue("FAULT PI RX\n", 0)) pi_fault_rx = 0;
    if (pi_fault_tx && Pi_Queue("FAULT PI TX\n", 0)) pi_fault_tx = 0;
    if (pi_fault_heartbeat && Pi_Queue("FAULT HEARTBEAT\n", 0)) pi_fault_heartbeat = 0;
    if (!pi_tx_active && pi_tx_tail != pi_tx_head) {
        PiTxLine *next = &pi_tx[pi_tx_tail];
        pi_tx_active = 1;
        if (HAL_UART_Transmit_IT(&huart3, (uint8_t *)next->data, next->length) != HAL_OK)
            pi_tx_active = 0;  /* Retry the same immutable line on the next pass. */
    }
}

void AppSerial_Task(void)
{
    Pi_TxTask();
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
        if ((!start_check_result && !Pi_TxFree()) || Bt_Free() < BT_TX_CAPACITY - 96U ||
            !StartCheck_Report("WAIT")) return;
        start_wait_sent = 1;
        if (!start_check_result) {
            char request[24];
            snprintf(request, sizeof(request), "CHECK_START,%s\n", start_check_tag);
            if (!Pi_Queue(request, 0))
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

/* TIM12 only drives servos 7 and 8. OC1PE/OC2PE are set by HAL PWM
 * configuration. Temporarily inhibit UEV so an overflow between the CCR
 * stores leaves the previous complete pair active. The counter keeps
 * running. A subsequent natural UEV transfers both preloads together. */
static uint8_t Gimbal_PendingAxes(void)
{
    return __HAL_TIM_GET_FLAG(&htim12, TIM_FLAG_UPDATE) ? 0U : gimbal_latch_mask;
}

static GimbalOutput Gimbal_Commanded(void)
{
    GimbalOutput pair = {{servo_us[6], servo_us[7]}, (uint8_t)(servo_enabled[6] | (servo_enabled[7] << 1))};
    return pair;
}

static uint8_t Gimbal_TryWritePair(GimbalOutput pair, uint8_t changed_axes, uint8_t automatic)
{
    /* Order an IRQ-observed stop/fault and a PWM commit, including neutral
     * on first enable. IRQs never manipulate timer or interpolation state. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((pair.enabled && servo_stop_requested) ||
        (automatic && (servo_stop_locked ||
                       pi_stop_count != pi_stops_held || pi_rx_corrupt || bt_rx_overflow))) {
        __set_PRIMASK(primask);
        return 0;
    }
    if (changed_axes) {
        uint32_t previous_udis = htim12.Instance->CR1 & TIM_CR1_UDIS;
        SET_BIT(htim12.Instance->CR1, TIM_CR1_UDIS);
        uint8_t pending = Gimbal_PendingAxes();
        if (!pending) gimbal_previous = gimbal_preload;
        __HAL_TIM_CLEAR_FLAG(&htim12, (uint32_t)TIM_FLAG_UPDATE);
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, (pair.enabled & 1U) ? pair.pulse[0] : 0U);
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, (pair.enabled & 2U) ? pair.pulse[1] : 0U);
        gimbal_preload = pair;
        gimbal_latch_mask = pending | changed_axes;
        if (!previous_udis) CLEAR_BIT(htim12.Instance->CR1, TIM_CR1_UDIS);
    }
    __set_PRIMASK(primask);
    return 1;
}

static void Servo_WriteManual(uint8_t id)
{
    if (id >= 6) {
        Gimbal_TryWritePair(Gimbal_Commanded(), (uint8_t)(1U << (id - 6)), 0);
    } else {
        __HAL_TIM_SET_COMPARE(servo_timer[id], servo_channel[id], servo_enabled[id] ? servo_us[id] : 0U);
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
            (servo_us[id] != gimbal_target[id - 6] ||
             (Gimbal_PendingAxes() & (1U << (id - 6))))) continue;

        uint8_t pending = servo_report_destination[id];
        char reply[40];
        int len;
        if ((pending & SERVO_REPORT_PI) && (int32_t)(now - servo_report_pi_due_ms[id]) >= 0) {
            /* CCR has reached the final target and had a PWM period to latch.
             * The camera remains the source of actual physical position. */
            len = snprintf(reply, sizeof(reply), "PWM_SET,%u,%u\n",
                           (unsigned)(id + 1), (unsigned)servo_us[id]);
            if (Pi_Queue(reply, 0))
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
static void Bt_DiscardQueuedMotion(uint32_t end)
{
    uint8_t selected = servo_selected;
    maze_collecting = 0;
    bt_c_pending = 0;
    bt_frame_type = 0;
    for (uint32_t pos = bt_rx_tail; (int32_t)(end - pos) > 0; ++pos) {
        unsigned i = pos % BT_RX_CAPACITY;
        switch (bt_rx[i]) {
        case '{': case '[': case '^': case '!': case '=': case ':':
        case 'M': /* A queued grant of automatic control also expires. */
        case 'F': case 'B': case 'L': case 'R': case 'Q': case 'E':
            bt_rx[i] = 0;
            break;
        case 'C':
            /* An unfinished C may acquire an A after this ownership boundary. */
            if (selected >= 6U || pos + 1U == end || bt_rx[(pos + 1U) % BT_RX_CAPACITY] == 'A')
                bt_rx[i] = 0;
            break;
        case '+': case '-': case 'Z':
            if (selected >= 6U) bt_rx[i] = 0;
            break;
        default:
            if (bt_rx[i] >= '1' && bt_rx[i] <= '8') selected = bt_rx[i] - '1';
        }
    }
}

static void Pi_CancelReceivedMotion(uint32_t end)
{
    /* A later operator takeover may already protect a longer prefix. */
    if ((int32_t)(end - pi_rx_tail) > 0 &&
        (!pi_cancel_old_motion || (int32_t)(end - pi_stale_until) > 0)) {
        pi_stale_until = end;
        pi_cancel_old_motion = 1;
    }
}

/* Revoke a queued stream including an unlatched TIM12 preload. Freeze update
 * transfers around the snapshot so a STOP never rewinds an already-applied
 * pair or lets a staged trajectory point through at the following overflow. */
static void Gimbal_ClearTrajectory(void)
{
    if (trajectory.running) {
        uint32_t previous_udis = htim12.Instance->CR1 & TIM_CR1_UDIS;
        SET_BIT(htim12.Instance->CR1, TIM_CR1_UDIS);
        if (Gimbal_PendingAxes()) {
            GimbalOutput held = gimbal_previous;
            Gimbal_TryWritePair(held, 3U, 0);
            servo_us[6] = held.pulse[0];
            servo_us[7] = held.pulse[1];
        }
        if (!previous_udis) CLEAR_BIT(htim12.Instance->CR1, TIM_CR1_UDIS);
    }
    Trajectory_Reset(&trajectory);
}

/* Hold the last commanded PWM; only explicit mode re-entry clears the latch. */
static void Pi_HoldThrough(uint32_t end, uint32_t bt_end)
{
    ++pi_session;
    Gimbal_ClearTrajectory();
    Pi_CancelReceivedMotion(end);
    Chassis_StopNow();
    Bt_DiscardQueuedMotion(bt_end);
    gimbal_started = 0;
    gimbal_step = gimbal_steps;
    gimbal_target[0] = servo_us[6];
    gimbal_target[1] = servo_us[7];
    servo_report_pending[6] = 0;
    servo_report_pending[7] = 0;
    pi_heartbeat_lost = 1;
}

void Pi_Hold(void)
{
    Pi_HoldThrough(pi_rx_head, bt_rx_head);
}

static void ServoStop_Report(void)
{
    const char *line = servo_stop_locked ? "GUARD,LOCKED\r\n" : "GUARD,NORMAL\r\n";
    Bt_Send((const uint8_t *)line, (uint16_t)strlen(line));
}

/* All three timers below exclusively drive servos. Latch zero preloads
 * together on each timer, including when the last target is still pending. */
static void ServoStop_ClearOutputs(void)
{
    for (unsigned id = 0; id < SERVO_COUNT; ++id) {
        servo_enabled[id] = 0;
        servo_report_pending[id] = 0;
        if (id < 6U) Servo_WriteManual(id);
    }
    Gimbal_TryWritePair(Gimbal_Commanded(), 3U, 0);
    htim5.Instance->EGR = TIM_EGR_UG;
    htim9.Instance->EGR = TIM_EGR_UG;
    htim12.Instance->EGR = TIM_EGR_UG;
}

static void ServoStop_Update(void)
{
    if (!servo_stop_requested) return;
    servo_stop_locked = 1;
    servo_stop_requested = 0;
    servo_stop_since = HAL_GetTick();
    bt_c_pending = bt_frame_type = 0;
    /* Discard the trajectory before the ordinary Pi link hold can restage
     * an old TIM12 pair. Manual chassis control is independent of the arm. */
    Trajectory_Reset(&trajectory);
    if (gimbal_auto_mode) Pi_Hold();
    ServoStop_ClearOutputs();
    ServoStop_Report();
}

static void ServoStop_Rearm(uint32_t stamp)
{
    if (servo_stop_locked) {
        uint32_t now = HAL_GetTick();
        uint32_t since_stop = now - servo_stop_since;
        if (gimbal_auto_mode || since_stop < SERVO_STOP_REARM_MS ||
            now - stamp > since_stop - SERVO_STOP_REARM_MS) {
            Bt_Send((const uint8_t *)"ERR GUARD ARM\r\n", 15);
            return;
        }
        servo_stop_locked = 0;
    }
    ServoStop_Report();
}

/* The timer write and admission form one transaction with the stop ISR.
 * This covers legacy C/+/- and the Android absolute pulse frame. */
static uint8_t Servo_ApplyManualPulse(uint8_t id, uint16_t width)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t stopped = servo_stop_requested || servo_stop_locked;
    uint8_t accepted = !stopped && pi_stop_count == pi_stops_held && !pi_rx_corrupt && !bt_rx_overflow;
    if (accepted) {
        servo_us[id] = width;
        servo_enabled[id] = 1;
        Servo_WriteManual(id);
    }
    __set_PRIMASK(primask);
    if (accepted) Servo_QueueReport(id, SERVO_REPORT_BT);
    else if (stopped) Bt_Send((const uint8_t *)"ERR GUARD LOCKED\r\n", 18);
    return accepted;
}

uint8_t Pi_SetMode(uint8_t enabled)
{
    bt_c_pending = 0;
    bt_frame_type = 0;
    ++pi_session;
    Gimbal_ClearTrajectory();
    Chassis_StopNow();
    gimbal_started = 0;
    gimbal_step = gimbal_steps;
    gimbal_target[0] = servo_us[6];
    gimbal_target[1] = servo_us[7];
    servo_report_pending[6] = servo_report_pending[7] = 0;
    gimbal_auto_mode = enabled;
    pi_mode_enter_ms = HAL_GetTick();
    pi_heartbeat_seen = 0;
    pi_heartbeat_lost = 0;
    const char *reply = enabled ? "MODE,MAZE\n" : "MODE,MANUAL\n";
    if (Pi_Queue(reply, 0)) return 1;
    Pi_Hold();  /* An unacknowledged mode transition cannot authorize motion. */
    pi_fault_tx = 1;
    Bt_Send((const uint8_t *)"ERR PI TX\r\n", 11);
    return 0;
}

void Pi_HeartbeatUpdate(void)
{
    if (!gimbal_auto_mode || pi_heartbeat_lost) return;
    /* Timestamp the observation before consuming TC, so a previously completed
     * on-time echo counts even if the scheduler resumes at the deadline. */
    uint32_t now = HAL_GetTick();
    Pi_RetireTransmission();
    uint32_t reference = pi_heartbeat_seen ? pi_heartbeat_last_ms : pi_mode_enter_ms;
    if ((int32_t)(now - reference) >= (int32_t)PI_HEARTBEAT_TIMEOUT_MS)
    {
        Pi_Hold();
        pi_fault_heartbeat = 1;
        Bt_Send((uint8_t *)"PI LINK LOST\r\n", 14);
    }
}

static void Gimbal_SetTarget(uint16_t p7, uint16_t p8)
{
    gimbal_target[0] = p7;
    gimbal_target[1] = p8;
    uint32_t span = 0;
    for (unsigned i = 0; i < 2; ++i) {
        gimbal_origin[i] = servo_us[6 + i];
        int32_t delta = (int32_t)gimbal_target[i] - gimbal_origin[i];
        uint32_t distance = (uint32_t)(delta < 0 ? -delta : delta);
        if (distance > span) span = distance;
    }
    gimbal_step = 0;
    gimbal_steps = (uint16_t)((span + GIMBAL_MAX_STEP_US - 1U) / GIMBAL_MAX_STEP_US);
}

/* GO starts one local MCU clock. Retire an endpoint only after TIM12's
 * natural update latched the pair. A ready next segment advances in this
 * same call; an empty non-terminal queue latches a fault and holds position. */
static void Gimbal_TrajectoryTick(uint32_t now)
{
    char event[TRAJECTORY_REPLY_SIZE];
    GimbalOutput next = Gimbal_Commanded();
    TrajectoryTick result = Trajectory_Advance(&trajectory, next.pulse, event);
    if (result == TRAJ_WRITE) {
        uint8_t changed = (next.pulse[0] != servo_us[6]) |
                          ((next.pulse[1] != servo_us[7]) << 1);
        if (!Gimbal_TryWritePair(next, changed, 1)) return;
        servo_us[6] = next.pulse[0];
        servo_us[7] = next.pulse[1];
    } else if (result == TRAJ_FAULT) {
        Pi_Hold();
    }
    gimbal_last_update = now;
    if (event[0] && !Pi_Queue(event, 0)) {
        Pi_Hold();
        pi_fault_tx = 1;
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

    uint32_t elapsed = now - gimbal_last_update;
    if (elapsed < GIMBAL_TICK_MS) return;
    if (trajectory.running) {
        /* Do not let foreground jitter accumulate into a drifting time base.
         * A full missed slot cannot be replayed as a double PWM step. */
        if (elapsed >= 2U * GIMBAL_TICK_MS) {
            Pi_Hold();
            if (!Pi_Queue("FAULT TRAJ TIMING\n", 0)) pi_fault_tx = 1;
        } else if (!Gimbal_PendingAxes()) {
            Gimbal_TrajectoryTick(gimbal_last_update + GIMBAL_TICK_MS);
        }
        return;
    }
    if (Gimbal_PendingAxes()) return;
    if (gimbal_step >= gimbal_steps) {
        gimbal_last_update = now;
        return;
    }

    uint16_t step = gimbal_step + 1U;
    GimbalOutput next = Gimbal_Commanded();
    uint8_t changed_axes = 0;
    for (unsigned i = 0; i < 2; ++i) {
        int32_t delta = (int32_t)gimbal_target[i] - gimbal_origin[i];
        /* Signed division rounds toward the origin so each moving axis
         * reaches its exact endpoint on the last shared step. */
        next.pulse[i] = (uint16_t)(gimbal_origin[i] + delta * step / gimbal_steps);
        if (next.pulse[i] != servo_us[6 + i]) changed_axes |= (uint8_t)(1U << i);
    }
    if (!Gimbal_TryWritePair(next, changed_axes, 1)) return;
    gimbal_step = step;
    gimbal_last_update = now;
    now = HAL_GetTick();
    for (unsigned i = 0; i < 2; ++i) {
        unsigned id = 6 + i;
        servo_us[id] = next.pulse[i];
        if ((changed_axes & (1U << i)) && servo_report_pending[id]) {
            servo_report_due_ms[id] = now + SERVO_REPORT_WAIT_MS;
            servo_report_pi_due_ms[id] = now + GIMBAL_TICK_MS;
        }
    }
}

/* strtol bounds overflowing numbers. Never narrow to a pulse before checking
 * the complete decimal field and its electrical range. */
static uint8_t Pi_ParseTarget(const char *line, long *p7, long *p8)
{
    if (strncmp(line, "G,", 2) != 0) return 0;
    char *end;
    const char *field = line + 2;
    *p7 = strtol(field, &end, 10);
    if (end == field || *end != ',') return 0;
    field = end + 1;
    *p8 = strtol(field, &end, 10);
    return end != field && *end == 0;
}

static uint8_t Gimbal_AcceptTarget(uint16_t p7, uint16_t p8)
{
    GimbalOutput start = Gimbal_Commanded();
    uint8_t enable = (uint8_t)(3U & ~start.enabled);
    for (unsigned i = 0; i < 2; ++i) {
        if (enable & (1U << i)) start.pulse[i] = 1500U;
    }
    start.enabled = 3U;
    if (!Gimbal_TryWritePair(start, enable, 1)) return 0;
    if (gimbal_started && gimbal_target[0] == p7 && gimbal_target[1] == p8) return 1;
    if (!gimbal_started) {
        /* Energize disabled channels at neutral before starting the segment. */
        servo_us[6] = start.pulse[0];
        servo_us[7] = start.pulse[1];
        servo_enabled[6] = servo_enabled[7] = 1;
        gimbal_started = 1;
        gimbal_last_update = HAL_GetTick();
    }
    Gimbal_SetTarget(p7, p8);
    Servo_QueueReport(6, SERVO_REPORT_PI | SERVO_REPORT_BT);
    Servo_QueueReport(7, SERVO_REPORT_PI | SERVO_REPORT_BT);
    return 1;
}

void Gimbal_ProcessCommand(void)
{
    static char frame[TRAJECTORY_LINE_SIZE];
    static uint8_t index = 0;
    static uint8_t discard = 0, stale_frame;
    static uint32_t frame_session;

    /* Snapshot STOP and its byte boundary together. IRQs never write PWM. */
    __disable_irq();
    uint32_t stops = pi_stop_count;
    uint32_t cutoff = pi_stop_end;
    uint32_t bt_cutoff = pi_stop_bt_end;
    uint8_t corrupt = pi_rx_corrupt;
    if (corrupt) {
        pi_rx_tail = pi_rx_head;
        pi_rx_corrupt = 0;
        /* The ISR still sees line boundaries while the ordinary ring is full. */
        discard = pi_stop_match != 0;
    }
    __enable_irq();
    if (corrupt) {
        index = stale_frame = 0;
        pi_cancel_old_motion = 0;
        pi_fault_rx = 1;
    }
    if (stops != pi_stops_held || corrupt) {
        Pi_HoldThrough(corrupt ? pi_rx_tail : cutoff, corrupt ? bt_rx_head : bt_cutoff);
        pi_stops_held = stops;
    }
    Pi_TxTask();
    /* One solicited reply at a time. This preserves order and, in particular,
     * makes a following G wait for the heartbeat echo to finish on the wire. */
    if (pi_tx_head != pi_tx_tail) return;
    for (unsigned budget = 0; budget < 32U && pi_rx_tail != pi_rx_head; ++budget) {
        uint8_t ch = pi_rx_buffer[pi_rx_tail % PI_RX_SIZE];
        ++pi_rx_tail;
        if (pi_cancel_old_motion) stale_frame = 1;
        if (pi_cancel_old_motion && pi_rx_tail == pi_stale_until)
            pi_cancel_old_motion = 0;

        // 收到换行符，说明一条指令结束
        if (ch == '\n')
        {
            if (!discard)
            {
                frame[index] = '\0';
                Pi_HeartbeatUpdate();

                uint8_t stale = stale_frame || frame_session != pi_session;
                if (stale &&
                    (frame[0] == 'G' || Trajectory_IsCommand(frame) || strncmp(frame, "MODE,", 5) == 0)) {
                    Pi_Queue("ERR NOT_READY\n", 0);
                }
                else if (Pi_IsHeartbeatFrame(frame, index)) {
                    /* The buffer also needs a NUL; maximum accepted input is
                     * 31 bytes, plus LF. Keep the original parse buffer intact. */
                    char echo[sizeof(frame) + 1];
                    memcpy(echo, frame, index);
                    echo[index] = '\n';
                    echo[index + 1U] = 0;
                    Pi_Queue(echo, !stale);
                }
                else if (strncmp(frame, "MR,", 3) == 0) {
                    if (index == 3U + MAZE_REPLY_DIGITS &&
                        strspn(frame + 3, "0123456789ABCDEF") == MAZE_REPLY_DIGITS) {
                        frame[index++] = '\r';
                        frame[index++] = '\n';
                        (void)Bt_TrySend((const uint8_t *)frame, index);
                    }
                }
                else if (strncmp(frame, "MX,", 3) == 0 || strncmp(frame, "MJ,", 3) == 0) {
                    /* One requested chunk in flight. Reserve TX room for control replies.
                     * Android verifies the sequence and CRC and can request that same chunk again. */
                    uint8_t photo = frame[1] == 'J';
                    if ((photo ? (index >= 19U && index <= 83U) : index == 32U) &&
                        strspn(frame + 3, photo ? "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/="
                                                : "0123456789ABCDEF") == (size_t)(index - 3U) &&
                        Bt_Free() >= index + 98U) {
                        frame[index++] = '\r';
                        frame[index++] = '\n';
                        (void)Bt_TrySend((uint8_t *)frame, index);
                    }
                }
                else if (strncmp(frame, "ST,", 3) == 0) { StartCheck_Reply(frame); }
                else if (strcmp(frame, "VERSION") == 0)
                {
                    const char *reply = "VERSION,ELECTRICAL_SAFE_1\n";
                    Pi_Queue(reply, 0);
                }
                else if (strcmp(frame, "STOP") == 0)
                {
                    /* A complete STOP was handled out of band before dispatch. */
                    (void)0;
                }
                else if (strcmp(frame, "MODE,MAZE") == 0) {
                    if (servo_stop_locked || servo_stop_requested) {
                        Pi_Queue("ERR SERVO GUARD\n", 0);
                    } else {
                        Bt_DiscardQueuedMotion(bt_rx_head);
                        Pi_SetMode(1);
                    }
                }
                else if (strcmp(frame, "MODE,MANUAL") == 0) {
                    Bt_DiscardQueuedMotion(bt_rx_head);
                    Pi_SetMode(0);
                }
                else if (strcmp(frame, "STATUS") == 0)
                {
                    char reply[80];
                    /* Auto reports both axes from one natural-latch snapshot.
                     * Manual STATUS retains the stored setpoints/enables. */
                    GimbalOutput pair = gimbal_auto_mode ?
                        (Gimbal_PendingAxes() ? gimbal_previous : gimbal_preload) : Gimbal_Commanded();
                    snprintf(reply, sizeof(reply), "STATE,%u,%u,%u,%u,%u,%u,%u\n",
                        gimbal_auto_mode, pi_heartbeat_lost, pi_heartbeat_seen,
                        pair.pulse[0], pair.pulse[1], pair.enabled & 1U, (pair.enabled >> 1) & 1U);
                    Pi_Queue(reply, 0);
                }
                else if (strcmp(frame, "LIMITS") == 0)
                {
                    char reply[64];
                    snprintf(reply, sizeof(reply), "LIMITS,0,%d,0,%d,1000,3000\n",
                             SERVO_PWM_FRAME_US, SERVO_PWM_FRAME_US);
                    Pi_Queue(reply, 0);
                }
                else if (Trajectory_IsCommand(frame)) {
                    char reply[TRAJECTORY_REPLY_SIZE];
                    GimbalOutput held = Gimbal_Commanded();
                    bool ready = gimbal_auto_mode && !pi_heartbeat_lost && pi_heartbeat_seen &&
                                 held.enabled == 3U && gimbal_step >= gimbal_steps &&
                                 (trajectory.last_id || !Gimbal_PendingAxes());
                    bool was_running = trajectory.running;
                    Trajectory_Command(&trajectory, frame, ready, held.pulse, reply);
                    if (!was_running && trajectory.running) {
                        gimbal_started = 1;
                        gimbal_last_update = HAL_GetTick();
                    }
                    Pi_Queue(reply, 0);
                }
                else if (frame[0] == 'G' && trajectory.last_id) {
                    Pi_Queue("ERR TRAJ ACTIVE\n", 0);
                }
                else if (frame[0] == 'G' && (!gimbal_auto_mode || pi_heartbeat_lost || !pi_heartbeat_seen))
                {
                    const char *reply = "ERR NOT_READY\n";
                    Pi_Queue(reply, 0);
                }
                /* Gimbal commands only run with a live, explicitly armed session. */
                else if (gimbal_auto_mode && !pi_heartbeat_lost && pi_heartbeat_seen)
                {
                    long p7, p8;
                    if (Pi_ParseTarget(frame, &p7, &p8))
                    {
                        if (ServoPulse_FitsFrame(p7) && ServoPulse_FitsFrame(p8))
                        {
                            Pi_Queue(Gimbal_AcceptTarget((uint16_t)p7, (uint16_t)p8) ?
                                     "OK G\n" : "ERR NOT_READY\n", 0);
                        }
                        else
                        {
                            Pi_Queue("ERR RANGE\n", 0);
                        }
                    } else if (frame[0] == 'G') {
                        Pi_Queue("ERR FORMAT\n", 0);
                    }
                }
            }

            if (discard && index >= 4U && !strncmp(frame, "SEG,", 4))
                Pi_Queue("ERR FORMAT\n", 0);
            // 清空当前帧，准备接收下一条
            index = 0;
            discard = stale_frame = 0;
            return;  /* At most one complete request per scheduling pass. */
        }
        else if (ch != '\r' && !discard)
        {
            if (ch >= 32U && ch <= 126U && index < sizeof(frame) - 1 &&
                (index < 31U || strncmp(frame, "SEG,", 4) == 0 ||
                 strncmp(frame, "MJ,", 3) == 0 || strncmp(frame, "MX,", 3) == 0))
            {
                if (index == 0) frame_session = pi_session;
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
    case '@':
        Bt_Send((const uint8_t *)"ARM_PRESETS,1\r\n", sizeof("ARM_PRESETS,1\r\n") - 1U);
        return;
    case '&':
        ServoStop_Report();
        return;
    case 'M':
        if (servo_stop_locked || servo_stop_requested) {
            Bt_Send((const uint8_t *)"ERR SERVO GUARD\r\n", 17);
            return;
        }
        Pi_CancelReceivedMotion(pi_rx_head);
        if (!Pi_SetMode(1)) return;
        Bt_Send((const uint8_t *)"MAZE ON\r\n", 9);
        return;
    case 'N':
        Pi_CancelReceivedMotion(pi_rx_head);
        if (!Pi_SetMode(0)) return;
        Bt_Send((const uint8_t *)"MAZE OFF\r\n", 10);
        return;
    case 'S':
        if (gimbal_auto_mode) Pi_HoldThrough(pi_rx_head, bt_rx_tail);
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
        servo_enabled[id] = 0;
        Servo_WriteManual(id);
        servo_report_pending[id] = 0;
        Bt_Send((const uint8_t *)"SERVO OFF\r\n", 11);
        return;
    }
    if (command == 'C') {
        if (Servo_ApplyManualPulse(id, servo_restore_us[id]))
            Bt_Send((const uint8_t *)"SERVO ON\r\n", 10);
    } else {
        if (!servo_enabled[id]) return;
        int next = servo_us[id] + (command == '+' ? (int)SERVO_STEP_US : -(int)SERVO_STEP_US);
        if (next < 0) next = 0;
        if (next > SERVO_PWM_FRAME_US) next = SERVO_PWM_FRAME_US;
        if (servo_us[id] == next) return;
        Servo_ApplyManualPulse(id, (uint16_t)next);
    }
}

typedef enum { PRESET_ORE, PRESET_GAME_TOOL, PRESET_HOME_ALL } ServoPreset;

static void Servo_ApplyPreset(ServoPreset preset)
{
    uint8_t all = preset == PRESET_HOME_ALL;
    /* Zero-based indices: pose commands own only physical joints 2 through 5. */
    unsigned first = all ? 0U : 1U;
    unsigned end = all ? SERVO_COUNT : 5U;
    uint16_t widths[SERVO_COUNT];
    memcpy(widths, servo_restore_us, sizeof(widths));
    if (preset == PRESET_ORE) widths[3] = 920U;
    if (preset == PRESET_GAME_TOOL) {
        widths[1] = 1390U;
        widths[2] = 650U;
        widths[3] = 990U;
    }
    if (servo_stop_locked || servo_stop_requested) {
        Bt_Send((const uint8_t *)"ERR SERVO GUARD\r\n", 17);
        return;
    }
    if (all && gimbal_auto_mode) {
        Bt_Send((const uint8_t *)"ERR MANUAL ONLY\r\n", 17);
        return;
    }
    /* Check for an intervening STOP before touching any channel. Commit the
     * two TIM12 preloads together even when a timer overflow is imminent. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (servo_stop_requested || pi_stop_count != pi_stops_held || pi_rx_corrupt || bt_rx_overflow) {
        __set_PRIMASK(primask);
        return;
    }
    for (unsigned id = first; id < end; ++id) {
        servo_us[id] = widths[id];
        servo_enabled[id] = 1;
        if (id < 6) Servo_WriteManual(id);
    }
    if (all) Gimbal_TryWritePair(Gimbal_Commanded(), 3U, 0);
    __set_PRIMASK(primask);
    for (unsigned id = first; id < end; ++id)
        Servo_QueueReport(id, SERVO_REPORT_BT);
    const char *ack = all ? "SERVO ALL ON\r\n" :
                      preset == PRESET_ORE ? "ARM,ORE\r\n" : "ARM,TOOL\r\n";
    Bt_Send((const uint8_t *)ack, (uint16_t)strlen(ack));
}

static void Servo_SetAbsolute(uint8_t id, uint16_t width)
{
    if (id >= SERVO_COUNT || !ServoPulse_FitsFrame(width)) {
        Bt_Send((const uint8_t *)"ERR SERVO RANGE\r\n", 17);
        return;
    }
    if (id >= 6 && gimbal_auto_mode) {
        Bt_Send((const uint8_t *)"ERR MANUAL ONLY\r\n", 17);
        return;
    }
    Servo_ApplyManualPulse(id, width);
}

/* The phone shares UART5 with manual controls. Payload bytes a..p have no
 * actuator meaning on older firmware. Only a complete envelope is forwarded. */
#define MAZE_REQUEST_DIGITS 23U
static char maze_request[3U + MAZE_REQUEST_DIGITS + 2U] = "MQ,";
static uint8_t maze_length;
static uint32_t maze_started;

static uint8_t Maze_BluetoothByte(uint8_t ch, uint32_t stamp)
{
    if (ch == '[' || ch == ']') {
        bt_frame_type = 0;
        (void)StartCheck_BtByte(ch);
        maze_collecting = ch == '[';
        maze_length = 0;
        maze_started = stamp;
        if (ch == ']') {
            static const char caps[] = "PHOTO,1\r\nMAZELINK,1\r\n";
            Bt_Send((const uint8_t *)caps, sizeof(caps)-1U);
        }
        return 1;
    }
    if (!maze_collecting) return 0;
    if (stamp - maze_started <= 350U) {
        if (ch >= 'a' && ch <= 'p' && maze_length < MAZE_REQUEST_DIGITS) {
            maze_request[3U + maze_length++] = "0123456789ABCDEF"[ch - 'a'];
            return 1;
        }
        if (ch == '.' && maze_length == MAZE_REQUEST_DIGITS &&
            HAL_GetTick() - maze_started <= 350U && Pi_TxFree() > 1U) {
            maze_request[3U + maze_length] = '\n';
            (void)Pi_Queue(maze_request, 0);
        }
    }
    maze_collecting = 0;
    return 0; /* In particular, an interrupting manual STOP still takes effect. */
}

static uint8_t Match_PhoneByte(uint8_t command, uint32_t stamp)
{
    unsigned digits;
    switch (command) {
    case '{': digits = 1; break;
    case '^': digits = 6; break;
    case '!': digits = 4; break;
    case '=': digits = 5; break;
    case ':': digits = 2; break;
    default: digits = 0; break;
    }
    if (digits) {
        (void)StartCheck_BtByte(command);
        bt_frame_type = command;
        bt_frame_start_ms = stamp;
        bt_frame_remaining = digits;
        bt_frame_payload = 0;
        return 1;
    }
    if (!bt_frame_type) return 0;
    uint8_t type = bt_frame_type;
    if (stamp - bt_frame_start_ms <= 150U) {
        if (command >= 'a' && command <= 'p' && bt_frame_remaining) {
            bt_frame_payload = (bt_frame_payload << 4) | (uint32_t)(command - 'a');
            --bt_frame_remaining;
            return 1;
        }
        if (command == '.' && bt_frame_remaining == 0) {
            bt_frame_type = 0;
            if (HAL_GetTick() - bt_frame_start_ms > 150U) return 1;
            if (type == '{') {
                if (bt_frame_payload <= 1U) Servo_ApplyPreset((ServoPreset)bt_frame_payload);
            } else if (type == '^') {
                Chassis_DriveBody((int)(bt_frame_payload >> 16) - 100,
                                  (int)((bt_frame_payload >> 8) & 255U) - 100,
                                  (int)(bt_frame_payload & 255U) - 100, gimbal_auto_mode);
            } else if (type == '=') {
                Servo_SetAbsolute((uint8_t)(bt_frame_payload >> 16), (uint16_t)bt_frame_payload);
            } else if (type == '!') {
                Chassis_DriveVector((int)(bt_frame_payload >> 8) - 100,
                                    (int)(bt_frame_payload & 255U) - 100, gimbal_auto_mode);
            } else {
                Chassis_SetGear((uint16_t)bt_frame_payload, gimbal_auto_mode);
            }
            return 1;
        }
    }
    bt_frame_type = 0;
    return 0; /* STOP and the other single-byte commands still take effect. */
}

static void Match_ProcessBluetooth(void)
{
    ServoStop_Update();
    uint8_t command = 0;
    uint8_t received = 0;
    uint32_t stamp = 0;
    __disable_irq();
    uint8_t overflow = bt_rx_overflow;
    if (!overflow && (pi_stop_count != pi_stops_held || pi_rx_corrupt)) {
        uint8_t next = bt_rx_tail != bt_rx_head ? bt_rx[bt_rx_tail % BT_RX_CAPACITY] : 0;
        if (next != 'N' && next != 'S') {
            __enable_irq();
            return;  /* Let the Pi stop take effect before another action. */
        }
    }
    if (overflow) {
        bt_rx_tail = bt_rx_head;
        bt_rx_overflow = 0;
    } else if (bt_rx_tail != bt_rx_head) {
        unsigned i = bt_rx_tail % BT_RX_CAPACITY;
        command = bt_rx[i];
        stamp = bt_rx_ms[i];
        received = 1;
        ++bt_rx_tail;
    }
    __enable_irq();
    if (overflow) {
        maze_collecting = 0;
        bt_c_pending = 0;
        bt_frame_type = 0;
        if (gimbal_auto_mode) Pi_Hold();
        else Chassis_StopNow();
        Bt_Send((const uint8_t *)"ERR BT RX\r\n", 11);
        return;
    }
    if (bt_c_pending) {
        uint32_t age = (received ? stamp : HAL_GetTick()) - bt_c_ms;
        if (!received && age < BT_C_WAIT_MS) return;
        bt_c_pending = 0;
        if (command == 'A' && age < BT_C_WAIT_MS) {
            Servo_ApplyPreset(PRESET_HOME_ALL);
            return;
        }
        if (command != 'M' && command != 'N' && command != 'S' && command != '%')
            Match_HandleBluetooth('C');
    }
    if (received && Maze_BluetoothByte(command, stamp)) return;
    if (received && Match_PhoneByte(command, stamp)) return;
    if (command == '%') {
        (void)StartCheck_BtByte(command);
        ServoStop_Rearm(stamp);
        return;
    }
    if (command == 'C') {
        /* Break an incomplete start-check nonce even if CA consumes this C. */
        (void)StartCheck_BtByte(command);
        bt_c_pending = 1;
        bt_c_ms = stamp;
    } else if (command) {
        Match_HandleBluetooth(command);
    }
}

static void Match_UpdateChassis(void)
{
    /* The Pi IRQ can post a stop between parsing and motor dispatch. */
    if (pi_stop_count != pi_stops_held || pi_rx_corrupt || bt_rx_overflow) {
        Chassis_StopNow();
        return;
    }
    Chassis_Task();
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
    ServoStop_Update();
    Chassis_CheckCommandTimeout();
    Pi_HeartbeatUpdate();
    Gimbal_ProcessCommand();
    Gimbal_Update();
    Servo_ReportUpdate();
    Pi_HeartbeatUpdate();
    Match_ProcessBluetooth();
    Match_UpdateChassis();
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
  htim5.Init.Period = SERVO_PWM_FRAME_US - 1;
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
  htim9.Init.Period = SERVO_PWM_FRAME_US - 1;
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
  htim12.Init.Period = SERVO_PWM_FRAME_US - 1;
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
    if (huart->Instance == USART3 && pi_tx_active) {
        pi_tx_done_ms = HAL_GetTick();
        pi_tx_done = 1;
    } else if (huart->Instance == UART5) {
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
        pi_stop_match = 5;  /* Require a clean line after a UART error. */
        pi_rx_corrupt = 1;
        if (huart->RxState == HAL_UART_STATE_READY)
            HAL_UART_Receive_IT(&huart3, &pi_rx_byte, 1);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5) {
        /* Reserve '|' even when the normal input ring is full. No PWM or
         * reply work in the ISR; the foreground consumes this latch first. */
        if (!huart->ErrorCode && bt_rx_byte == '|')
            servo_stop_requested = 1;
        else if (huart->ErrorCode || bt_rx_head - bt_rx_tail >= BT_RX_CAPACITY - 1U)
            bt_rx_overflow = 1;
        else {
            unsigned i = bt_rx_head % BT_RX_CAPACITY;
            bt_rx[i] = bt_rx_byte;
            bt_rx_ms[i] = HAL_GetTick();
            ++bt_rx_head;
        }
        HAL_UART_Receive_IT(&huart5, &bt_rx_byte, 1);
        return;
    }
    if (huart->Instance == USART3)
    {
        /* Recognize the legacy exact ASCII line independently of ordinary
         * queue space. An ISR only posts an event; the main loop owns motors. */
        uint8_t byte = pi_rx_byte;
        if (huart->ErrorCode) {
            pi_rx_corrupt = 1;
            pi_stop_match = 5;
        } else {
            if (pi_rx_head - pi_rx_tail < PI_RX_SIZE - 1U) {
                pi_rx_buffer[pi_rx_head % PI_RX_SIZE] = byte;
                ++pi_rx_head;
            } else {
                pi_rx_corrupt = 1;
            }
            if (byte == '\n') {
                if (pi_stop_match == 4U) {
                    pi_stop_end = pi_rx_head;
                    pi_stop_bt_end = bt_rx_head;
                    ++pi_stop_count;
                }
                pi_stop_match = 0;
            } else if (byte != '\r') {
                if (pi_stop_match < 4U && byte == (uint8_t)"STOP"[pi_stop_match])
                    ++pi_stop_match;
                else
                    pi_stop_match = 5;
            }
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
