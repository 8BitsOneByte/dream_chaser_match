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
#include <stdlib.h>
#include "link_watchdog.h"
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
LinkWatchdog pi_link = {0};

// 舵机数量
#define SERVO_COUNT 8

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


/* ===== Gimbal Servo 7 & 8 ===== */

// 初次联调使用的脉宽限制，之后按实际机构重新标定
#define GIMBAL7_MIN_US 1000
#define GIMBAL7_MAX_US 2000

#define GIMBAL8_MIN_US 1000
#define GIMBAL8_MAX_US 2000

// 云台目标脉宽
uint16_t gimbal_target[2] = {1500, 1500};

// 是否已经收到第一条有效云台命令
uint8_t gimbal_started = 0;

// 上一次更新舵机位置的时间
uint32_t gimbal_last_update = 0;

/* ===== Four Motor Control ===== */

#define MOTOR_PWM_MAX 800
#define DRIVE_TEST_SPEED 60

/*
 * Encoder/PI control configuration.
 * CPR means the quadrature counts for ONE FULL OUTPUT-WHEEL revolution,
 * NOT the pulses for one revolution of the motor before its gearbox.
 * A value of zero deliberately prevents PI from being enabled.
 * Measure all four CPRs before changing these values.
 */
#define ENCODER_SAMPLE_MS     50U
#define DRIVE_TARGET_RPM     100
#define PI_PWM_FEEDFORWARD   60
#define PI_PWM_SAFE_MAX      75
#define PI_NO_PULSE_LIMIT     8U
#define ENCODER_CPR_A         0U
#define ENCODER_CPR_B         0U
#define ENCODER_CPR_C         0U
#define ENCODER_CPR_D         0U

/* A=front left, B=rear left, C=rear right, D=front right. */
TIM_HandleTypeDef *motor_encoder_timer[4] = {
    &htim1, &htim2, &htim3, &htim4
};

const uint16_t motor_encoder_cpr[4] = {
    ENCODER_CPR_A, ENCODER_CPR_B,
    ENCODER_CPR_C, ENCODER_CPR_D
};

uint16_t encoder_previous_count[4] = {0};
int16_t encoder_delta[4] = {0};
int32_t encoder_total[4] = {0};
uint16_t encoder_rpm[4] = {0};
uint8_t encoder_seen[4] = {0};
uint8_t encoder_no_pulse_samples[4] = {0};
int32_t motor_pi_integral[4] = {0};
uint32_t encoder_update_ms = 0;
uint8_t motor_pi_enabled = 0;  /* Default: tested open-loop control. */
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

void Chassis_Update(void)
{
    uint32_t now = HAL_GetTick();

    // 每20ms更新一次
    if (now - motor_update_ms < 20)
    {
        return;
    }

    motor_update_ms = now;

    for (int i = 0; i < 4; i++)
    {
        int16_t current = motor_current[i];
        int16_t target = motor_target[i];

        // 加速
        if (current < target)
        {
            current += 10;

            if (current > target)
            {
                current = target;
            }
        }

        // 减速
        else if (current > target)
        {
            current -= 10;

            if (current < target)
            {
                current = target;
            }
        }

        motor_current[i] = current;

        /* In PI mode Encoder_Update() owns non-zero PWM commands. */
        if (!motor_pi_enabled || current == 0)
        {
            Motor_SetPower(i, current);
        }
    }
}

void Chassis_StopNow(void)
{
    for (int i = 0; i < 4; i++)
    {
        motor_target[i] = 0;
        motor_current[i] = 0;
        motor_pi_integral[i] = 0;
        encoder_no_pulse_samples[i] = 0;

        Motor_SetPower(i, 0);
    }

    chassis_running = 0;
}

/*
 * Read each encoder every 50 ms. 16-bit subtraction is wrap-safe as long
 * as each wheel generates fewer than 32768 counts per sampling interval.
 */
void Encoder_Update(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - encoder_update_ms;

    if (elapsed < ENCODER_SAMPLE_MS)
    {
        return;
    }

    encoder_update_ms = now;

    for (int i = 0; i < 4; i++)
    {
        uint16_t count = (uint16_t)__HAL_TIM_GET_COUNTER(motor_encoder_timer[i]);
        int16_t delta = (int16_t)(uint16_t)(count - encoder_previous_count[i]);
        uint32_t magnitude = (delta < 0) ? (uint32_t)(-(int32_t)delta)
                                         : (uint32_t)delta;

        encoder_previous_count[i] = count;
        encoder_delta[i] = delta;
        encoder_total[i] += delta;
        if (magnitude != 0U)
        {
            encoder_seen[i] = 1;
        }

        if (motor_encoder_cpr[i] != 0U)
        {
            /* rpm = counts * 60000 / (counts_per_rev * milliseconds) */
            uint32_t denominator = (uint32_t)motor_encoder_cpr[i] * elapsed;
            uint32_t rpm = (magnitude * 60000U) / denominator;
            encoder_rpm[i] = (rpm > 65535U) ? 65535U : (uint16_t)rpm;
        }
        else
        {
            encoder_rpm[i] = 0;
        }
    }

    if (!motor_pi_enabled)
    {
        return;
    }

    for (int i = 0; i < 4; i++)
    {
        int32_t requested = motor_current[i];
        int32_t direction = (requested >= 0) ? 1 : -1;
        int32_t target_rpm;
        int32_t error;
        int32_t feedforward;
        int32_t power;

        if (requested == 0 || !chassis_running)
        {
            motor_pi_integral[i] = 0;
            encoder_no_pulse_samples[i] = 0;
            Motor_SetPower((uint8_t)i, 0);
            continue;
        }

        if (requested < 0)
        {
            requested = -requested;
        }

        target_rpm = requested * DRIVE_TARGET_RPM / DRIVE_TEST_SPEED;
        error = target_rpm - (int32_t)encoder_rpm[i];

        /* A missing/disconnected encoder must not make PI run at full power. */
        if (target_rpm >= 40 && encoder_delta[i] == 0)
        {
            if (encoder_no_pulse_samples[i] < 255U)
            {
                encoder_no_pulse_samples[i]++;
            }
        }
        else
        {
            encoder_no_pulse_samples[i] = 0;
        }

        if (encoder_no_pulse_samples[i] >= PI_NO_PULSE_LIMIT)
        {
            Chassis_StopNow();
            motor_pi_enabled = 0;
            motor_encoder_fault = 1;
            return;
        }

        /* Integer PI: P=error/4, I=sum(error)/40, with integral limiting. */
        motor_pi_integral[i] += error;
        if (motor_pi_integral[i] > 3000)
        {
            motor_pi_integral[i] = 3000;
        }
        else if (motor_pi_integral[i] < -3000)
        {
            motor_pi_integral[i] = -3000;
        }

        feedforward = requested * PI_PWM_FEEDFORWARD / DRIVE_TEST_SPEED;
        power = feedforward + error / 4 + motor_pi_integral[i] / 40;

        if (power > PI_PWM_SAFE_MAX)
        {
            power = PI_PWM_SAFE_MAX;
        }
        else if (power < 0)
        {
            power = 0;
        }

        Motor_SetPower((uint8_t)i, (int16_t)(direction * power));
    }
}


/* Heartbeat safety is executed by STM32, not delegated to the Pi. */
static void Pi_Reply(const char *text) {
    HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)strlen(text), 20);
}
static void Link_Freeze(const char *reason) {
    Chassis_StopNow();
    gimbal_started = 0;
    gimbal_target[0] = servo_us[6];
    gimbal_target[1] = servo_us[7];
    /* Keep the current CCR/PWM and holding torque, as requested. */
    Pi_Reply(reason);
    HAL_UART_Transmit(&huart5, (uint8_t *)reason, (uint16_t)strlen(reason), 20);
}
static void Link_Poll(void) {
    if (Link_Check(&pi_link, HAL_GetTick())) Link_Freeze("FAULT HB_TIMEOUT\n");
}
static void Maze_Enter(void) {
    Chassis_StopNow();
    gimbal_started = 0;
    gimbal_target[0] = servo_us[6];
    gimbal_target[1] = servo_us[7];
    gimbal_auto_mode = 1;
    Link_Enter(&pi_link, HAL_GetTick());
    Pi_Reply("MODE MAZE\n");
}
static void Maze_Exit(void) {
    Chassis_StopNow();
    gimbal_started = 0;
    gimbal_target[0] = servo_us[6];
    gimbal_target[1] = servo_us[7];
    gimbal_auto_mode = 0;
    Link_Exit(&pi_link);
    Pi_Reply("MODE MANUAL\n");
}
static int Link_Process(const char *frame) {
    char reply[80];
    Link_Poll(); /* A heartbeat arriving after deadline must not revive motion. */
    if (strncmp(frame,"H,",2)==0) {
        const char *p=frame+2;
        uint32_t seq=0;
        if (!*p) { Pi_Reply("ERR HB\n"); return 1; }
        for (;*p;p++) {
            if (*p<'0' || *p>'9' || seq>429496729U ||
                (seq==429496729U && *p>'5')) { Pi_Reply("ERR HB\n"); return 1; }
            seq=seq*10U+(uint32_t)(*p-'0');
        }
        Link_Heartbeat(&pi_link,HAL_GetTick(),seq);
        snprintf(reply,sizeof(reply),"HB,%lu,%u,%u\n",(unsigned long)seq,
                 pi_link.maze,pi_link.fault);
        Pi_Reply(reply); return 1;
    }
    if (strcmp(frame,"MODE,MAZE")==0) { Maze_Enter(); return 1; }
    if (strcmp(frame,"MODE,MANUAL")==0) { Maze_Exit(); return 1; }
    if (strcmp(frame,"STOP")==0) {
        if (gimbal_auto_mode) {
            pi_link.fault=1; Link_Freeze("FAULT HOST_STOP\n");
        } else {
            Chassis_StopNow(); Pi_Reply("STOPPED\n");
        }
        return 1;
    }
    if (strcmp(frame,"LIMITS")==0) {
        Pi_Reply("LIMITS,1000,2000,1000,2000,1000,3000\n"); return 1;
    }
    if (strcmp(frame,"STATUS")==0) {
        snprintf(reply,sizeof(reply),"STATE,%u,%u,%u,%u,%u\n",gimbal_auto_mode,
                 pi_link.fault,pi_link.seen,servo_us[6],servo_us[7]);
        Pi_Reply(reply); return 1;
    }
    return 0;
}

void Gimbal_Update(void)
{
    if (!gimbal_auto_mode || !gimbal_started || !Link_CanMove(&pi_link, HAL_GetTick()))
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
    uint16_t budget = PI_RX_SIZE;
    while (pi_rx_tail != pi_rx_head && budget--)
    {
        uint8_t ch = pi_rx_buffer[pi_rx_tail];

        pi_rx_tail =
            (uint8_t)((pi_rx_tail + 1) % PI_RX_SIZE);

        // 收到换行符，说明一条指令结束
        if (ch == '\n')
        {
            frame[index] = '\0';
            if (!discard && Link_Process(frame)) {
                /* Heartbeat/status/mode consumed without a movement target. */
            } else if (!discard && !gimbal_auto_mode) {
                Pi_Reply("ERR MODE\n");
            } else if (!discard && !Link_CanMove(&pi_link, HAL_GetTick())) {
                Pi_Reply(pi_link.fault ? "ERR FAULT_LATCHED\n" : "ERR HEARTBEAT_REQUIRED\n");
            } else if (!discard) {
                int p7, p8;
                char extra;

                // 解析格式：G,1500,1500
                if (sscanf(
                        frame,
                        "G,%d,%d%c",
                        &p7,
                        &p8,
                        &extra
                    ) == 2)
                {
                    // 检查7、8号舵机目标是否越界
                    if (p7 >= GIMBAL7_MIN_US &&
                        p7 <= GIMBAL7_MAX_US &&
                        p8 >= GIMBAL8_MIN_US &&
                        p8 <= GIMBAL8_MAX_US)
                    {
                        // 更新云台目标位置
                        gimbal_target[0] = (uint16_t)p7;
                        gimbal_target[1] = (uint16_t)p8;

                        // 第一次收到有效命令
                        if (!gimbal_started)
                        {
                            // 7号舵机尚未使能时才初始化PWM
                            if (!servo_enabled[6])
                            {
                                servo_us[6] = (uint16_t)p7;
                                servo_enabled[6] = 1;

                                __HAL_TIM_SET_COMPARE(
                                    &htim12,
                                    TIM_CHANNEL_1,
                                    servo_us[6]
                                );
                            }

                            // 8号舵机尚未使能时才初始化PWM
                            if (!servo_enabled[7])
                            {
                                servo_us[7] = (uint16_t)p8;
                                servo_enabled[7] = 1;

                                __HAL_TIM_SET_COMPARE(
                                    &htim12,
                                    TIM_CHANNEL_2,
                                    servo_us[7]
                                );
                            }

                            gimbal_started = 1;
                        }

                        // 回复树莓派：指令已接收
                        HAL_UART_Transmit(
                            &huart3,
                            (uint8_t *)"OK G\n",
                            5,
                            20
                        );
                    }
                    else
                    {
                        // 目标位置超出限制
                        HAL_UART_Transmit(
                            &huart3,
                            (uint8_t *)"ERR RANGE\n",
                            10,
                            20
                        );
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
		
		Link_Poll();
		Gimbal_ProcessCommand();
		Link_Poll();

		Gimbal_Update();
		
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
    if (bt_cmd == 'M') {
        Maze_Enter();
        HAL_UART_Transmit(&huart5, (uint8_t *)"MAZE ON\r\n", 9, 20);
    } else if (bt_cmd == 'N') {
        Maze_Exit();
        HAL_UART_Transmit(&huart5, (uint8_t *)"MAZE OFF\r\n", 10, 20);
    }

    // S：立即停止四台电机
else if (bt_cmd == 'S')
{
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
    char response[120];
    int length = snprintf(
        response, sizeof(response),
        "D:%d,%d,%d,%d T:%ld,%ld,%ld,%ld PI:%u\r\n",
        (int)encoder_delta[0], (int)encoder_delta[1],
        (int)encoder_delta[2], (int)encoder_delta[3],
        (long)encoder_total[0], (long)encoder_total[1],
        (long)encoder_total[2], (long)encoder_total[3],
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
            motor_pi_integral[i] = 0;
            encoder_no_pulse_samples[i] = 0;
        }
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
        servo_us[servo_selected] < (servo_selected >= 6 ? 2000 : 1550))
    {
        uint16_t max_us = servo_selected >= 6 ? 2000 : 1550;
        servo_us[servo_selected] = servo_us[servo_selected] + 10 > max_us ? max_us : servo_us[servo_selected] + 10;

        __HAL_TIM_SET_COMPARE(
            servo_timer[servo_selected],
            servo_channel[servo_selected],
            servo_us[servo_selected]
        );
    }
}

// -：减少10us
else if (bt_cmd == '-' &&
         !(gimbal_auto_mode && servo_selected >= 6))
{
    if (servo_enabled[servo_selected] &&
        servo_us[servo_selected] > (servo_selected >= 6 ? 1000 : 1450))
    {
        uint16_t min_us = servo_selected >= 6 ? 1000 : 1450;
        servo_us[servo_selected] = servo_us[servo_selected] < min_us + 10 ? min_us : servo_us[servo_selected] - 10;

        __HAL_TIM_SET_COMPARE(
            servo_timer[servo_selected],
            servo_channel[servo_selected],
            servo_us[servo_selected]
        );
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
