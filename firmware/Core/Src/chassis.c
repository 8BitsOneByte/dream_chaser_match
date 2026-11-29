#include "chassis.h"

#include "main.h"
#include "app_serial.h"
#include "speed_control.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern TIM_HandleTypeDef htim8;
extern UART_HandleTypeDef huart5;

static uint32_t motor_last_cmd_ms = 0;

#define MOTOR_PWM_MAX 800
#define DRIVE_DEFAULT_RPM 100
#define DRIVE_MIN_RPM      40
#define DRIVE_MAX_RPM     250
#define OPEN_MAX_GEAR     120
#define DRIVE_RPM_STEP     10
#define DRIVE_START_RPM    20

static int16_t drive_rpm = DRIVE_DEFAULT_RPM;
/* Percentages of the chosen gear. Kept in body coordinates so a live gear
 * change preserves angle even after previous wheel-speed rounding. */
static int16_t forward_percent, left_percent, turn_percent;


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
static int16_t ramp_origin[4];
static int ramp_span, ramp_progress;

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

static void Chassis_SetTargets(void)
{
    /* A/B/C/D: front left, rear left, rear right, front right. Scale the
     * four wheels together when their mix would exceed the selected gear. */
    const int wheel[4] = {
        forward_percent + left_percent + turn_percent,
        forward_percent - left_percent + turn_percent,
        forward_percent + left_percent - turn_percent,
        forward_percent - left_percent - turn_percent
    };
    int scale = 100;
    for (int i = 0; i < 4; i++) {
        if (abs(wheel[i]) > scale) scale = abs(wheel[i]);
    }
    int16_t target[4];
    for (int i = 0; i < 4; i++) {
        target[i] = (int16_t)(wheel[i] * motor_polarity[i] * drive_rpm / scale);
    }
    if (memcmp(target, motor_target, sizeof(target)) == 0) return;
    memcpy(motor_target, target, sizeof(target));
    ramp_span = ramp_progress = 0;
    for (int i = 0; i < 4; i++) {
        if (!chassis_running && SpeedControl_IsClosedLoop()) {
            motor_current[i] = (int16_t)(target[i] * DRIVE_START_RPM / drive_rpm);
        }
        ramp_origin[i] = motor_current[i];
        int distance = abs(target[i] - motor_current[i]);
        if (distance > ramp_span) ramp_span = distance;
    }
    if (!chassis_running) motor_update_ms = HAL_GetTick();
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

    ramp_progress += MOTOR_RAMP_STEP;
    if (ramp_progress > ramp_span) ramp_progress = ramp_span;
    for (int i = 0; i < 4; i++) {
        /* One ramp progress for every wheel, including on a direction change:
         * independent clamping would initially steer a diagonal as a straight. */
        if (ramp_span != 0) {
            motor_current[i] = (int16_t)(ramp_origin[i] +
                (motor_target[i] - ramp_origin[i]) * ramp_progress / ramp_span);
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

    ramp_span = ramp_progress = 0;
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
    SpeedControl_Update(motor_current, Motor_SetPower);
}

static int Chassis_MaxGear(void)
{
    /* Only PI mode has RPM feedback. Keep the existing open-loop duty range. */
    return SpeedControl_IsClosedLoop() ? DRIVE_MAX_RPM : OPEN_MAX_GEAR;
}

void Chassis_SetGear(uint16_t rpm, uint8_t auto_mode)
{
    if (auto_mode) return;
    if (rpm < DRIVE_MIN_RPM || rpm > Chassis_MaxGear() || rpm % DRIVE_RPM_STEP != 0) {
        AppSerial_Send(&huart5, (const uint8_t *)"ERR SPEED\r\n", 11);
        return;
    }
    drive_rpm = (int16_t)rpm;
    if (chassis_running) Chassis_SetTargets();

    char reply[24];
    int length = snprintf(reply, sizeof(reply), "SPEED,%d\r\n", (int)drive_rpm);
    if (length > 0 && length < (int)sizeof(reply))
        AppSerial_Send(&huart5, (const uint8_t *)reply, (uint16_t)length);
}

static void Chassis_Drive(int16_t forward, int16_t left, int16_t turn)
{
    if (SpeedControl_IsClosedLoop() && !SpeedControl_HasCalibration()) {
        AppSerial_Send(&huart5, (const uint8_t *)"ERR CPR UNKNOWN\r\n", 17);
        return;
    }
    if (forward == 0 && left == 0 && turn == 0) {
        Chassis_StopNow();
    } else {
        forward_percent = forward;
        left_percent = left;
        turn_percent = turn;
        Chassis_SetTargets();
        motor_last_cmd_ms = HAL_GetTick();
        chassis_running = 1;
    }
    AppSerial_Send(&huart5, (const uint8_t *)"OK D\r\n", 6);
}

void Chassis_DriveBody(int16_t forward_pc, int16_t left_pc, int16_t turn_pc, uint8_t auto_mode)
{
    if (!auto_mode && forward_pc >= -100 && forward_pc <= 100 &&
        left_pc >= -100 && left_pc <= 100 && turn_pc >= -100 && turn_pc <= 100) {
        Chassis_Drive(forward_pc, left_pc, turn_pc);
    }
}

void Chassis_DriveVector(int16_t forward_pc, int16_t left_pc, uint8_t auto_mode)
{
    Chassis_DriveBody(forward_pc, left_pc, 0, auto_mode);
}

void Chassis_HandleBluetooth(uint8_t bt_cmd, uint8_t auto_mode)
{
    if (bt_cmd == 0x60U) {
        /* Separate probe keeps the exact capability reply used by v0.4. */
        AppSerial_Send(&huart5, (const uint8_t *)"MIX,1\r\n", 7);
        return;
    }
    if (bt_cmd == '~') {
        /* Version 2: proportional vector, absolute gear and absolute servo. */
        AppSerial_Send(&huart5, (const uint8_t *)"CTRL,2,250\r\n", 12);
        return;
    }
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
        SpeedControl_SetClosedLoop(false);
        if (drive_rpm > OPEN_MAX_GEAR) drive_rpm = OPEN_MAX_GEAR;
        AppSerial_Send(
            &huart5, (uint8_t *)"PI OFF\r\n", 8);
    }
    else if (!auto_mode && (bt_cmd == '<' || bt_cmd == '>'))
    {
        int next = drive_rpm + (bt_cmd == '>' ? DRIVE_RPM_STEP : -DRIVE_RPM_STEP);
        if (next < DRIVE_MIN_RPM) next = DRIVE_MIN_RPM;
        if (next > Chassis_MaxGear()) next = Chassis_MaxGear();
        Chassis_SetGear((uint16_t)next, 0);
    }
    else if (!auto_mode) {
        switch (bt_cmd) {
        case 'F': Chassis_Drive(100, 0, 0); break;
        case 'B': Chassis_Drive(-100, 0, 0); break;
        case 'L': Chassis_Drive(0, 100, 0); break;
        case 'R': Chassis_Drive(0, -100, 0); break;
        case 'Q': Chassis_Drive(0, 0, 100); break;
        case 'E': Chassis_Drive(0, 0, -100); break;
        }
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
