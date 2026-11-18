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
uint8_t bt_cmd = 0;

uint8_t motor_dir = 'S';

uint32_t motor_last_cmd_ms = 0;

uint32_t motor_last_stop_ms = 0;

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

/* ===== Four Motor Control ===== */

#define MOTOR_PWM_MAX 800
#define DRIVE_TEST_SPEED 60


/* ===== Encoder / PI Control Configuration ===== */

#define ENCODER_SAMPLE_MS       50U

#define DRIVE_TARGET_RPM        100.0f

#define PI_PWM_SAFE_MAX         75.0f

#define PI_KP                   0.30f
#define PI_KI                   0.60f

#define PI_INTEGRAL_LIMIT       20.0f
#define PI_RPM_FILTER_ALPHA     0.40f
#define PI_RPM_DEADBAND         1.0f

#define PI_NO_PULSE_LIMIT       8U

/* Feedforward PWM at 100 RPM */
const float motor_ff_pwm_100rpm[4] = {
    60.0f, 60.0f, 60.0f, 60.0f
};

/* Encoder CPR */
#define ENCODER_CPR_A           1320U
#define ENCODER_CPR_B           1320U
#define ENCODER_CPR_C           1320U
#define ENCODER_CPR_D           1320U

TIM_HandleTypeDef *motor_encoder_timer[4] = {
    &htim1, &htim2, &htim3, &htim4
};

const uint16_t motor_encoder_cpr[4] = {
    ENCODER_CPR_A,
    ENCODER_CPR_B,
    ENCODER_CPR_C,
    ENCODER_CPR_D
};

/* Encoder feedback */
uint16_t encoder_previous_count[4] = {0};
int16_t encoder_delta[4] = {0};
int32_t encoder_total[4] = {0};

uint16_t encoder_rpm[4] = {0};
float encoder_rpm_filtered[4] = {0};

uint8_t encoder_seen[4] = {0};
uint8_t encoder_no_pulse_samples[4] = {0};

/* PI controller */
float motor_pi_integral[4] = {0};

uint16_t motor_target_rpm[4] = {0};
uint16_t motor_pi_pwm[4] = {0};

int8_t motor_last_direction[4] = {0};

uint32_t encoder_update_ms = 0;

uint8_t motor_pi_enabled = 0;
uint8_t motor_encoder_fault = 0;

 

// 四台电机的PWM通道：A、B、C、D
const uint32_t motor_pwm_channel[4] = {
    TIM_CHANNEL_4,
    TIM_CHANNEL_3,
    TIM_CHANNEL_2,
    TIM_CHANNEL_1
};

// 四台电机方向GPIO
GPIO_TypeDef *motor_dir_port[4] = {
    MOTOR_AIN2_GPIO_Port,
    MOTOR_BIN2_GPIO_Port,
    MOTOR_CIN2_GPIO_Port,
    MOTOR_DIN2_GPIO_Port
};

const uint16_t motor_dir_pin[4] = {
    MOTOR_AIN2_Pin,
    MOTOR_BIN2_Pin,
    MOTOR_CIN2_Pin,
    MOTOR_DIN2_Pin
};

// 电机方向修正
// 机械安装完成后根据实际转向调整
int8_t motor_polarity[4] = {
    1, -1, -1, -1
};

// 四台电机目标速度：-100~100
int16_t motor_target[4] = {0};

// 四台电机当前速度
int16_t motor_current[4] = {0};

// 电机更新计时
uint32_t motor_update_ms = 0;

// 底盘是否正在运动
uint8_t chassis_running = 0;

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

void Chassis_StopNow(void);
void Chassis_Update(void);
void Encoder_Update(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Motor_SetPower(uint8_t id, int16_t power)
{
    if (id >= 4)
    {
        return;
    }

    // 限制速度范围
    if (power > 100)
    {
        power = 100;
    }

    if (power < -100)
    {
        power = -100;
    }

    uint32_t pwm;

    // 停止
    if (power == 0)
    {
        __HAL_TIM_SET_COMPARE(
            &htim8,
            motor_pwm_channel[id],
            0
        );

        HAL_GPIO_WritePin(
            motor_dir_port[id],
            motor_dir_pin[id],
            GPIO_PIN_RESET
        );

        return;
    }

    // 正转
    if (power > 0)
    {
        pwm = (uint32_t)power * 8;

        HAL_GPIO_WritePin(
            motor_dir_port[id],
            motor_dir_pin[id],
            GPIO_PIN_RESET
        );

        __HAL_TIM_SET_COMPARE(
            &htim8,
            motor_pwm_channel[id],
            pwm
        );
    }

    // 反转
    else
    {
        pwm = MOTOR_PWM_MAX -
              (uint32_t)(-power) * 8;

        HAL_GPIO_WritePin(
            motor_dir_port[id],
            motor_dir_pin[id],
            GPIO_PIN_SET
        );

        __HAL_TIM_SET_COMPARE(
            &htim8,
            motor_pwm_channel[id],
            pwm
        );
    }
}

void Chassis_Move(
    int16_t forward,
    int16_t left,
    int16_t turn
)
{
    // 麦克纳姆轮运动学计算
    int16_t wheel[4];

    // A电机：左前轮
wheel[0] = forward + left + turn;

// B电机：左后轮
wheel[1] = forward - left + turn;

// C电机：右后轮
wheel[2] = forward + left - turn;

// D电机：右前轮
wheel[3] = forward - left - turn;

    // 找到最大绝对速度
    int16_t max_speed = 100;

    for (int i = 0; i < 4; i++)
    {
        int16_t value = wheel[i];

        if (value < 0)
        {
            value = -value;
        }

        if (value > max_speed)
        {
            max_speed = value;
        }
    }

    // 归一化到-100~100
    for (int i = 0; i < 4; i++)
    {
        motor_target[i] =
            wheel[i] * 100 / max_speed;

        motor_target[i] *= motor_polarity[i];
    }
}


/*
 * Slew motor_current toward motor_target.
 * This limits command steps; PI speed regulation runs separately in
 * Encoder_Update(). Update interval and step are conservative starting values.
 */
#define MOTOR_UPDATE_INTERVAL_MS 10U
#define MOTOR_RAMP_STEP 5

void Chassis_Update(void)
{
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - motor_update_ms) < MOTOR_UPDATE_INTERVAL_MS)
    {
        return;
    }
    motor_update_ms = now;

    for (int i = 0; i < 4; i++)
    {
        if (motor_current[i] < motor_target[i])
        {
            int16_t difference = motor_target[i] - motor_current[i];
            motor_current[i] += (difference > MOTOR_RAMP_STEP)
                              ? MOTOR_RAMP_STEP : difference;
        }
        else if (motor_current[i] > motor_target[i])
        {
            int16_t difference = motor_current[i] - motor_target[i];
            motor_current[i] -= (difference > MOTOR_RAMP_STEP)
                              ? MOTOR_RAMP_STEP : difference;
        }

        /* In open-loop mode, apply the ramped command directly.
           In PI mode, Encoder_Update() owns the motor output. */
        if (!motor_pi_enabled)
        {
            Motor_SetPower((uint8_t)i, motor_current[i]);
        }
    }
}


void Encoder_Update(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - encoder_update_ms;

    if (elapsed < ENCODER_SAMPLE_MS)
    {
        return;
    }

    encoder_update_ms = now;

    float dt = (float)elapsed / 1000.0f;

    uint32_t magnitude[4] = {0};

    /* 1. Read four encoders and calculate RPM */
    for (int i = 0; i < 4; i++)
    {
        uint16_t count =
            (uint16_t)__HAL_TIM_GET_COUNTER(
                motor_encoder_timer[i]);

        int16_t delta =
            (int16_t)(uint16_t)(
                count - encoder_previous_count[i]);

        encoder_previous_count[i] = count;
        encoder_delta[i] = delta;
        encoder_total[i] += delta;

        magnitude[i] = (delta < 0)
            ? (uint32_t)(-(int32_t)delta)
            : (uint32_t)delta;

        if (magnitude[i] > 0)
        {
            encoder_seen[i] = 1;
        }

        if (motor_encoder_cpr[i] == 0)
        {
            encoder_rpm[i] = 0;
            encoder_rpm_filtered[i] = 0;
            continue;
        }

        float raw_rpm =
            ((float)magnitude[i] * 60.0f) /
            ((float)motor_encoder_cpr[i] * dt);

        /* First-order low-pass filter */
        encoder_rpm_filtered[i] +=
            PI_RPM_FILTER_ALPHA *
            (raw_rpm - encoder_rpm_filtered[i]);

        encoder_rpm[i] =
            (uint16_t)(encoder_rpm_filtered[i] + 0.5f);
    }

    /* 2. Open-loop mode: only measure encoder speed */
    if (!motor_pi_enabled)
    {
        return;
    }

    /* 3. Four independent PI controllers */
    for (int i = 0; i < 4; i++)
    {
        int32_t requested = motor_current[i];

        if (requested == 0 || !chassis_running)
        {
            motor_pi_integral[i] = 0;
            motor_target_rpm[i] = 0;
            motor_pi_pwm[i] = 0;

            encoder_no_pulse_samples[i] = 0;
            motor_last_direction[i] = 0;

            Motor_SetPower((uint8_t)i, 0);
            continue;
        }

        int32_t direction =
            (requested > 0) ? 1 : -1;

        if (requested < 0)
        {
            requested = -requested;
        }

        /* Reset integral when direction changes */
        if (motor_last_direction[i] != 0 &&
            motor_last_direction[i] != direction)
        {
            motor_pi_integral[i] = 0;
        }

        motor_last_direction[i] = (int8_t)direction;

        /* Calculate target RPM */
        float target_rpm =
            (float)requested *
            DRIVE_TARGET_RPM /
            (float)DRIVE_TEST_SPEED;

        motor_target_rpm[i] =
            (uint16_t)(target_rpm + 0.5f);

        if (target_rpm < 5.0f)
        {
            motor_pi_integral[i] = 0;
            motor_pi_pwm[i] = 0;
            Motor_SetPower((uint8_t)i, 0);
            continue;
        }

        /* 4. Encoder failure protection */
        if (target_rpm >= 40.0f && magnitude[i] == 0)
        {
            if (encoder_no_pulse_samples[i] < 255)
            {
                encoder_no_pulse_samples[i]++;
            }
        }
        else
        {
            encoder_no_pulse_samples[i] = 0;
        }

        if (encoder_no_pulse_samples[i] >=
            PI_NO_PULSE_LIMIT)
        {
            Chassis_StopNow();
            motor_pi_enabled = 0;
            motor_encoder_fault = 1;
            return;
        }

        /* 5. Calculate PI error */
        float error =
            target_rpm - encoder_rpm_filtered[i];

        if (error > -PI_RPM_DEADBAND &&
            error < PI_RPM_DEADBAND)
        {
            error = 0.0f;
        }

        /* 6. Feedforward */
        float feedforward =
            motor_ff_pwm_100rpm[i] *
            target_rpm / DRIVE_TARGET_RPM;

        /* 7. Candidate integral */
        float candidate_integral =
            motor_pi_integral[i] +
            PI_KI * error * dt;

        if (candidate_integral > PI_INTEGRAL_LIMIT)
        {
            candidate_integral = PI_INTEGRAL_LIMIT;
        }
        else if (candidate_integral < -PI_INTEGRAL_LIMIT)
        {
            candidate_integral = -PI_INTEGRAL_LIMIT;
        }

        /* 8. Anti-windup */
        float candidate_output =
            feedforward +
            PI_KP * error +
            candidate_integral;

        if (!((candidate_output > PI_PWM_SAFE_MAX &&
               error > 0.0f) ||
              (candidate_output < 0.0f &&
               error < 0.0f)))
        {
            motor_pi_integral[i] = candidate_integral;
        }

        /* 9. Final output */
        float output =
            feedforward +
            PI_KP * error +
            motor_pi_integral[i];

        if (output > PI_PWM_SAFE_MAX)
        {
            output = PI_PWM_SAFE_MAX;
        }
        else if (output < 0.0f)
        {
            output = 0.0f;
        }

        uint16_t pwm =
            (uint16_t)(output + 0.5f);

        motor_pi_pwm[i] = pwm;

        /* Preserve MP6508 direction handling */
        Motor_SetPower(
            (uint8_t)i,
            (int16_t)(direction * pwm));
    }
}


void Chassis_StopNow(void)
{
    for (int i = 0; i < 4; i++)
    {
        motor_target[i] = 0;
        motor_current[i] = 0;
        motor_pi_integral[i] = 0.0f;
        motor_target_rpm[i] = 0;
        motor_pi_pwm[i] = 0;
        encoder_no_pulse_samples[i] = 0;
        motor_last_direction[i] = 0;

        Motor_SetPower((uint8_t)i, 0);
    }

    chassis_running = 0;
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
    servo_report_due_ms[id] = HAL_GetTick() + SERVO_REPORT_WAIT_MS;
}

void Servo_ReportUpdate(void)
{
    uint32_t now = HAL_GetTick();

    for (uint8_t id = 0; id < SERVO_COUNT; id++)
    {
        if (!servo_report_pending[id] ||
            (int32_t)(now - servo_report_due_ms[id]) < 0)
        {
            continue;
        }

        /* PI-commanded gimbal channels still need to reach the last target. */
        if ((servo_report_destination[id] & SERVO_REPORT_PI) &&
            id >= 6 && gimbal_auto_mode && gimbal_started &&
            servo_us[id] != gimbal_target[id - 6])
        {
            continue;
        }

        uint8_t destination = servo_report_destination[id];
        char reply[40];
        int len;
        servo_report_pending[id] = 0;

        if (destination & SERVO_REPORT_PI)
        {
            len = snprintf(reply, sizeof(reply),
                           "PWM_SET,%u,%u\n",
                           (unsigned int)(id + 1), (unsigned int)servo_us[id]);
            if (len > 0 && len < (int)sizeof(reply))
            {
                HAL_UART_Transmit(&huart3, (uint8_t *)reply, (uint16_t)len, 30);
            }
        }

        if (destination & SERVO_REPORT_BT)
        {
            len = snprintf(reply, sizeof(reply),
                           "PWM_SET,%u,%u\r\n",
                           (unsigned int)(id + 1), (unsigned int)servo_us[id]);
            if (len > 0 && len < (int)sizeof(reply))
            {
                HAL_UART_Transmit(&huart5, (uint8_t *)reply, (uint16_t)len, 60);
            }
        }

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

/* Hold the last commanded PWM; only explicit mode re-entry clears the latch. */
void Pi_Hold(void)
{
    Chassis_StopNow();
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
        HAL_UART_Transmit(&huart5, (uint8_t *)"PI LINK LOST\r\n", 14, 50);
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
    while (pi_rx_tail != pi_rx_head)
    {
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
                        if (gimbal_auto_mode)
                        {
                            char status[48];
                            int len = snprintf(status, sizeof(status),
                                               "PI OK %s\r\n", frame);
                            if (len > 0 && len < (int)sizeof(status))
                            {
                                HAL_UART_Transmit(&huart5, (uint8_t *)status,
                                                  (uint16_t)len, 60);
                            }
                        }
                    }
                }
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
                else if (strcmp(frame, "MODE,MAZE") == 0) { Pi_SetMode(1); }
                else if (strcmp(frame, "MODE,MANUAL") == 0) { Pi_SetMode(0); }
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
// 初始化并启动四路电机PWM
for (int i = 0; i < 4; i++)
{
    // 初始PWM为0
    __HAL_TIM_SET_COMPARE(
        &htim8,
        motor_pwm_channel[i],
        0
    );

    // 方向引脚初始化为低电平
    HAL_GPIO_WritePin(
        motor_dir_port[i],
        motor_dir_pin[i],
        GPIO_PIN_RESET
    );

    // 启动对应PWM通道
    if (HAL_TIM_PWM_Start(
            &htim8,
            motor_pwm_channel[i]) != HAL_OK)
    {
        Error_Handler();
    }
}

// Start quadrature encoders. Schematic: A=TIM1, B=TIM2, C=TIM3, D=TIM4.
for (int i = 0; i < 4; i++)
{
    if (HAL_TIM_Encoder_Start(
            motor_encoder_timer[i], TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    encoder_previous_count[i] =
        (uint16_t)__HAL_TIM_GET_COUNTER(motor_encoder_timer[i]);
}
encoder_update_ms = HAL_GetTick();

  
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

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
		Pi_HeartbeatUpdate();
		Gimbal_ProcessCommand();

		Gimbal_Update();

		Servo_ReportUpdate();

		Pi_HeartbeatUpdate();
		
		Chassis_Update();

		Encoder_Update();

		if (motor_encoder_fault)
		{
		    motor_encoder_fault = 0;
		    HAL_UART_Transmit(
		        &huart5, (uint8_t *)"ERR ENCODER STOP\r\n", 18, 100);
		}
		
		// 接收手机蓝牙发送的字符
if (HAL_UART_Receive(
        &huart5,
        &bt_cmd,
        1,
        5) == HAL_OK)
{
 

    // M：进入迷宫自动模式
    if (bt_cmd == 'M')
    {
        Pi_SetMode(1);
        HAL_UART_Transmit(&huart5, (uint8_t *)"MAZE ON\r\n", 9, 20);
    }
    else if (bt_cmd == 'N')
    {
        Pi_SetMode(0);
        HAL_UART_Transmit(&huart5, (uint8_t *)"MAZE OFF\r\n", 10, 20);
    }

    // S：立即停止四台电机
else if (bt_cmd == 'S')
{
    if (gimbal_auto_mode) Pi_Hold();
    Chassis_StopNow();

    HAL_UART_Transmit(
        &huart5,
        (uint8_t *)"OK S\r\n",
        6,
        20
    );
}

// V: read the latest signed encoder deltas and accumulated counts.
// This also works with ENCODER_CPR_x = 0 (before calibration).
else if (bt_cmd == 'V')
{
    char response[220];
    int length = snprintf(
        response, sizeof(response),
        "D:%d,%d,%d,%d T:%ld,%ld,%ld,%ld "
        "RPM:%u,%u,%u,%u PWM:%u,%u,%u,%u "
        "TG:%u,%u,%u,%u PI:%u\r\n",
        (int)encoder_delta[0], (int)encoder_delta[1],
        (int)encoder_delta[2], (int)encoder_delta[3],
        (long)encoder_total[0], (long)encoder_total[1],
        (long)encoder_total[2], (long)encoder_total[3],
        (unsigned int)encoder_rpm[0],
        (unsigned int)encoder_rpm[1],
        (unsigned int)encoder_rpm[2],
        (unsigned int)encoder_rpm[3],
        (unsigned int)motor_pi_pwm[0],
        (unsigned int)motor_pi_pwm[1],
        (unsigned int)motor_pi_pwm[2],
        (unsigned int)motor_pi_pwm[3],
        (unsigned int)motor_target_rpm[0],
        (unsigned int)motor_target_rpm[1],
        (unsigned int)motor_target_rpm[2],
        (unsigned int)motor_target_rpm[3],
        (unsigned int)motor_pi_enabled);

    if (length > 0)
    {
        if (length >= (int)sizeof(response))
        {
            length = (int)sizeof(response) - 1;
        }
        HAL_UART_Transmit(
            &huart5, (uint8_t *)response, (uint16_t)length, 150);
    }
}

// T: reset encoder accumulation while the chassis is stopped.
else if (bt_cmd == 'T')
{
    if (chassis_running)
    {
        HAL_UART_Transmit(
            &huart5, (uint8_t *)"ERR STOP FIRST\r\n", 16, 100);
    }
    else
    {
        for (int i = 0; i < 4; i++)
        {
            encoder_total[i] = 0;
            encoder_delta[i] = 0;
            encoder_previous_count[i] =
                (uint16_t)__HAL_TIM_GET_COUNTER(motor_encoder_timer[i]);
        }
        encoder_update_ms = HAL_GetTick();
        HAL_UART_Transmit(
            &huart5, (uint8_t *)"ENC RESET\r\n", 11, 100);
    }
}

// P: opt into PI only after ALL output-shaft CPRs are configured.
// Never change the operating mode while the robot is moving.
else if (bt_cmd == 'P')
{
    uint8_t cpr_known = 1;
    uint8_t encoder_verified = 1;
    for (int i = 0; i < 4; i++)
    {
        if (motor_encoder_cpr[i] == 0U)
        {
            cpr_known = 0;
        }
        if (!encoder_seen[i])
        {
            encoder_verified = 0;
        }
    }

    if (chassis_running)
    {
        HAL_UART_Transmit(
            &huart5, (uint8_t *)"ERR STOP FIRST\r\n", 16, 100);
    }
    else if (!cpr_known)
    {
        HAL_UART_Transmit(
            &huart5, (uint8_t *)"ERR CPR UNKNOWN\r\n", 17, 100);
    }
    else if (!encoder_verified)
    {
        HAL_UART_Transmit(
            &huart5, (uint8_t *)"ERR ENCODER TEST\r\n", 18, 100);
    }
    else
    {
        motor_pi_enabled = 1;
        for (int i = 0; i < 4; i++)
        {
            motor_pi_integral[i] = 0.0f;
            motor_target_rpm[i] = 0;
            motor_pi_pwm[i] = 0;
            encoder_rpm_filtered[i] = 0.0f;
            encoder_no_pulse_samples[i] = 0;
            motor_last_direction[i] = 0;
        }
        encoder_update_ms = HAL_GetTick();
        HAL_UART_Transmit(
            &huart5, (uint8_t *)"PI ON\r\n", 7, 100);
    }
}

// O: disable PI; stop the chassis before changing back to open loop.
else if (bt_cmd == 'O')
{
    Chassis_StopNow();
    motor_pi_enabled = 0;
    HAL_UART_Transmit(
        &huart5, (uint8_t *)"PI OFF\r\n", 8, 100);
}

// 六个方向控制指令
else if (!gimbal_auto_mode &&
        (bt_cmd == 'F' ||
         bt_cmd == 'B' ||
         bt_cmd == 'L' ||
         bt_cmd == 'R' ||
         bt_cmd == 'Q' ||
         bt_cmd == 'E'))
{
    int16_t forward = 0;
    int16_t left = 0;
    int16_t turn = 0;

    switch (bt_cmd)
    {
        case 'F':
            forward = DRIVE_TEST_SPEED;
            break;

        case 'B':
            forward = -DRIVE_TEST_SPEED;
            break;

        case 'L':
            left = DRIVE_TEST_SPEED;
            break;

        case 'R':
            left = -DRIVE_TEST_SPEED;
            break;

        case 'Q':
            turn = DRIVE_TEST_SPEED;
            break;

        case 'E':
            turn = -DRIVE_TEST_SPEED;
            break;

        default:
            break;
    }

    // 计算四轮目标转速
    Chassis_Move(forward, left, turn);

    // 更新通信时间
    motor_last_cmd_ms = HAL_GetTick();

    chassis_running = 1;

    HAL_UART_Transmit(
        &huart5,
        (uint8_t *)"OK D\r\n",
        6,
        20
    );
}
				

     

// 选择舵机：1~8
else if (bt_cmd >= '1' && bt_cmd <= '8')
{
    servo_selected = bt_cmd - '1';

    HAL_UART_Transmit(
        &huart5,
        (uint8_t *)"SELECTED\r\n",
        10,
        20
    );
}

// C：将选中的舵机设置为1500us
else if (bt_cmd == 'C' &&
         !(gimbal_auto_mode && servo_selected >= 6))
{
    servo_us[servo_selected] = 1500;
    servo_enabled[servo_selected] = 1;

    __HAL_TIM_SET_COMPARE(
        servo_timer[servo_selected],
        servo_channel[servo_selected],
        1500
    );

    Servo_QueueReport(servo_selected, SERVO_REPORT_BT);

    HAL_UART_Transmit(
        &huart5,
        (uint8_t *)"SERVO ON\r\n",
        10,
        20
    );
}

// +：增加10us
else if (bt_cmd == '+' &&
         !(gimbal_auto_mode && servo_selected >= 6))
{
    if (servo_enabled[servo_selected] &&
        servo_us[servo_selected] < SERVO_MAX_US)
    {
        uint16_t next = servo_us[servo_selected] + SERVO_STEP_US;
        if (next > SERVO_MAX_US)
        {
            next = SERVO_MAX_US;
        }
        servo_us[servo_selected] = next;

        __HAL_TIM_SET_COMPARE(
            servo_timer[servo_selected],
            servo_channel[servo_selected],
            servo_us[servo_selected]
        );

        Servo_QueueReport(servo_selected, SERVO_REPORT_BT);
    }
}

// -：减少10us
else if (bt_cmd == '-' &&
         !(gimbal_auto_mode && servo_selected >= 6))
{
    if (servo_enabled[servo_selected] &&
        servo_us[servo_selected] > SERVO_MIN_US)
    {
        uint16_t next = servo_us[servo_selected] - SERVO_STEP_US;
        if (next < SERVO_MIN_US)
        {
            next = SERVO_MIN_US;
        }
        servo_us[servo_selected] = next;

        __HAL_TIM_SET_COMPARE(
            servo_timer[servo_selected],
            servo_channel[servo_selected],
            servo_us[servo_selected]
        );

        Servo_QueueReport(servo_selected, SERVO_REPORT_BT);
    }
}

// Z：关闭当前舵机PWM
else if (bt_cmd == 'Z' &&
         !(gimbal_auto_mode && servo_selected >= 6))
{
    __HAL_TIM_SET_COMPARE(
        servo_timer[servo_selected],
        servo_channel[servo_selected],
        0
    );

    servo_enabled[servo_selected] = 0;
    servo_report_pending[servo_selected] = 0;

    HAL_UART_Transmit(
        &huart5,
        (uint8_t *)"SERVO OFF\r\n",
        11,
        20
    );
}
}

// 蓝牙运动指令超时保护
if (chassis_running &&
    HAL_GetTick() - motor_last_cmd_ms > 300)
{
    Chassis_StopNow();
}
  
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
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        uint8_t next =
            (uint8_t)((pi_rx_head + 1) % PI_RX_SIZE);

        // 缓冲区没满，保存新收到的字节
        if (next != pi_rx_tail)
        {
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
