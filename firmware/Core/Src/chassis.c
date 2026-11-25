#include "chassis.h"

#include "main.h"
#include "app_serial.h"
#include "speed_control.h"
#include <stdio.h>

extern TIM_HandleTypeDef htim8;
extern UART_HandleTypeDef huart5;

static uint32_t motor_last_cmd_ms = 0;

#define MOTOR_PWM_MAX 800
#define DRIVE_DEFAULT_RPM 100
#define DRIVE_MIN_RPM      40
#define DRIVE_MAX_RPM     120
#define DRIVE_RPM_STEP     10
#define DRIVE_START_RPM    20

static int16_t drive_rpm = DRIVE_DEFAULT_RPM;


// 四台电机的PWM通道：A、B、C、D
static const uint32_t motor_pwm_channel[4] = {
    TIM_CHANNEL_4,
    TIM_CHANNEL_3,
    TIM_CHANNEL_2,
    TIM_CHANNEL_1
};

// 四台电机方向GPIO
static GPIO_TypeDef *motor_dir_port[4] = {
    MOTOR_AIN2_GPIO_Port,
    MOTOR_BIN2_GPIO_Port,
    MOTOR_CIN2_GPIO_Port,
    MOTOR_DIN2_GPIO_Port
};

static const uint16_t motor_dir_pin[4] = {
    MOTOR_AIN2_Pin,
    MOTOR_BIN2_Pin,
    MOTOR_CIN2_Pin,
    MOTOR_DIN2_Pin
};

// 电机方向修正
// 机械安装完成后根据实际转向调整
static int8_t motor_polarity[4] = {
    1, -1, -1, -1
};

// 四轮目标转速（有符号 RPM）
static int16_t motor_target[4] = {0};

// 四轮经过斜坡的目标转速（有符号 RPM）
static int16_t motor_current[4] = {0};

// 电机更新计时
static uint32_t motor_update_ms = 0;

// 底盘是否正在运动
static uint8_t chassis_running = 0;

static void Motor_SetPower(uint8_t id, int16_t power)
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

static void Chassis_Move(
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
    int16_t max_speed = drive_rpm;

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

    // 按同一比例限制各轮目标转速（RPM）
    for (int i = 0; i < 4; i++)
    {
        motor_target[i] =
            wheel[i] * drive_rpm / max_speed;

        motor_target[i] *= motor_polarity[i];
    }
}


/*
 * Slew motor_current toward motor_target.
 * This limits command steps; PI speed regulation runs separately in
 * SpeedControl_Update(). Update interval and step are conservative starting values.
 */
#define MOTOR_UPDATE_INTERVAL_MS 10U
#define MOTOR_RAMP_STEP 5

static void Chassis_Update(void)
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
        if (!SpeedControl_IsClosedLoop())
        {
            Motor_SetPower((uint8_t)i, motor_current[i] * 60 / DRIVE_DEFAULT_RPM);
        }
    }
}


void Chassis_StopNow(void)
{
    for (int i = 0; i < 4; i++)
    {
        motor_target[i] = 0;
        motor_current[i] = 0;
        Motor_SetPower((uint8_t)i, 0);
    }

    SpeedControl_Stop();
    chassis_running = 0;
}

void Chassis_Init(void)
{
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

    SpeedControl_Init();
}

void Chassis_Task(void)
{
    Chassis_Update();
    if (SpeedControl_Update(motor_current, Motor_SetPower))
    {
        Chassis_StopNow();
        AppSerial_Send(
            &huart5, (uint8_t *)"ERR ENCODER STOP\r\n", 18);
    }
}

void Chassis_HandleBluetooth(uint8_t bt_cmd, uint8_t auto_mode)
{
    if (bt_cmd == 'J')
    {
        char reply[80];
        uint32_t last_ms, max_ms, late;
        SpeedControl_GetTiming(&last_ms, &max_ms, &late);
        int length = snprintf(reply, sizeof(reply),
            "CTRL_MS,%lu,%lu,LATE,%lu,TX_DROP,%lu\r\n",
            (unsigned long)last_ms, (unsigned long)max_ms,
            (unsigned long)late, (unsigned long)AppSerial_Dropped());
        if (length > 0 && length < (int)sizeof(reply))
        {
            AppSerial_Send(&huart5, (uint8_t *)reply, (uint16_t)length);
        }
        return;
    }

    // V: read the latest signed encoder deltas and accumulated counts.
    // This also works with ENCODER_CPR_x = 0 (before calibration).
    if (bt_cmd == 'V')
    {
        char response[220];
        int length = SpeedControl_FormatStatus(response, sizeof(response));

        if (length > 0)
        {
            if (length >= (int)sizeof(response))
            {
                length = (int)sizeof(response) - 1;
            }
            AppSerial_Send(
                &huart5, (uint8_t *)response, (uint16_t)length);
        }
    }

    // T: reset encoder accumulation while the chassis is stopped.
    else if (bt_cmd == 'T')
    {
        if (chassis_running)
        {
            AppSerial_Send(
                &huart5, (uint8_t *)"ERR STOP FIRST\r\n", 16);
        }
        else
        {
            SpeedControl_ResetCounts();
            AppSerial_Send(
                &huart5, (uint8_t *)"ENC RESET\r\n", 11);
        }
    }

    else if (bt_cmd == 'P')
    {
        if (chassis_running)
        {
            AppSerial_Send(
                &huart5, (uint8_t *)"ERR STOP FIRST\r\n", 16);
        }
        else if (!SpeedControl_HasCalibration())
        {
            AppSerial_Send(
                &huart5, (uint8_t *)"ERR CPR UNKNOWN\r\n", 17);
        }
        else
        {
            SpeedControl_SetClosedLoop(true);
            AppSerial_Send(
                &huart5, (uint8_t *)"PI ON\r\n", 7);
        }
    }
    else if (bt_cmd == 'O')
    {
        Chassis_StopNow();
        if (SpeedControl_HasFault())
        {
            AppSerial_Send(
                &huart5, (uint8_t *)"ERR ENCODER STOP\r\n", 18);
            return;
        }
        SpeedControl_SetClosedLoop(false);
        AppSerial_Send(
            &huart5, (uint8_t *)"PI OFF\r\n", 8);
    }
    else if (!auto_mode && (bt_cmd == '<' || bt_cmd == '>'))
    {
        int16_t previous_rpm = drive_rpm;
        if (bt_cmd == '<' && drive_rpm > DRIVE_MIN_RPM)
        {
            drive_rpm -= DRIVE_RPM_STEP;
        }
        else if (bt_cmd == '>' && drive_rpm < DRIVE_MAX_RPM)
        {
            drive_rpm += DRIVE_RPM_STEP;
        }

        if (chassis_running && drive_rpm != previous_rpm)
        {
            for (int i = 0; i < 4; i++)
            {
                motor_target[i] = (int16_t)((int32_t)motor_target[i] * drive_rpm / previous_rpm);
            }
        }

        char reply[24];
        int length = snprintf(reply, sizeof(reply), "SPEED,%d\r\n", (int)drive_rpm);
        if (length > 0 && length < (int)sizeof(reply))
        {
            AppSerial_Send(&huart5, (uint8_t *)reply, (uint16_t)length);
        }
    }

    // 六个方向控制指令
    else if (!auto_mode &&
            (bt_cmd == 'F' ||
             bt_cmd == 'B' ||
             bt_cmd == 'L' ||
             bt_cmd == 'R' ||
             bt_cmd == 'Q' ||
             bt_cmd == 'E'))
    {
        if (SpeedControl_HasFault())
        {
            AppSerial_Send(
                &huart5, (uint8_t *)"ERR ENCODER STOP\r\n", 18);
            return;
        }
        if (SpeedControl_IsClosedLoop() && !SpeedControl_HasCalibration())
        {
            AppSerial_Send(
                &huart5, (uint8_t *)"ERR CPR UNKNOWN\r\n", 17);
            return;
        }

        int16_t forward = 0;
        int16_t left = 0;
        int16_t turn = 0;

        switch (bt_cmd)
        {
            case 'F':
                forward = drive_rpm;
                break;

            case 'B':
                forward = -drive_rpm;
                break;

            case 'L':
                left = drive_rpm;
                break;

            case 'R':
                left = -drive_rpm;
                break;

            case 'Q':
                turn = drive_rpm;
                break;

            case 'E':
                turn = -drive_rpm;
                break;

            default:
                break;
        }

        // 计算四轮目标转速
        Chassis_Move(forward, left, turn);
        if (!chassis_running && SpeedControl_IsClosedLoop())
        {
            /* Give all wheels their first setpoint together, with the same
               proportions as the commanded motion. */
            for (int i = 0; i < 4; i++)
            {
                motor_current[i] =
                    (int16_t)((int32_t)motor_target[i] * DRIVE_START_RPM / drive_rpm);
            }
            motor_update_ms = HAL_GetTick();
        }

        // 更新通信时间
        motor_last_cmd_ms = HAL_GetTick();

        chassis_running = 1;

        AppSerial_Send(
            &huart5,
            (uint8_t *)"OK D\r\n",
            6);
    }
}

void Chassis_CheckCommandTimeout(void)
{
    // 蓝牙运动指令超时保护
    if (chassis_running &&
        HAL_GetTick() - motor_last_cmd_ms > 300)
    {
        Chassis_StopNow();
    }
}
