#include "speed_control.h"

#include "main.h"
#include <stdio.h>

extern TIM_HandleTypeDef htim1, htim2, htim3, htim4;

/* ===== Encoder / PI Control Configuration ===== */

#define ENCODER_SAMPLE_MS       20U

#define FEEDFORWARD_REFERENCE_RPM        100.0f

#define PI_PWM_SAFE_MAX         75.0f

#define PI_KP                   0.30f
#define PI_KI                   0.60f

#define PI_INTEGRAL_LIMIT       20.0f
#define PI_RPM_FILTER_ALPHA     0.65f
#define PI_RPM_DEADBAND         1.0f

#define PI_NO_PULSE_TIMEOUT_MS 400U

/* Feedforward PWM at 100 RPM */
static const float motor_ff_pwm_100rpm[4] = {
    60.0f, 60.0f, 60.0f, 60.0f
};

/* Encoder CPR */
#define ENCODER_CPR_A           1320U
#define ENCODER_CPR_B           1320U
#define ENCODER_CPR_C           1320U
#define ENCODER_CPR_D           1320U

static TIM_HandleTypeDef *motor_encoder_timer[4] = {
    &htim1, &htim2, &htim3, &htim4
};

static const uint16_t motor_encoder_cpr[4] = {
    ENCODER_CPR_A,
    ENCODER_CPR_B,
    ENCODER_CPR_C,
    ENCODER_CPR_D
};

/* Encoder feedback */
static uint16_t encoder_previous_count[4] = {0};
static int16_t encoder_delta[4] = {0};
static int32_t encoder_total[4] = {0};

static uint16_t encoder_rpm[4] = {0};
static float encoder_rpm_filtered[4] = {0};

static uint32_t encoder_no_pulse_ms[4] = {0};

/* PI controller */
static float motor_pi_integral[4] = {0};

static uint16_t motor_target_rpm[4] = {0};
static uint16_t motor_pi_pwm[4] = {0};

static int8_t motor_last_direction[4] = {0};

static uint32_t encoder_update_ms = 0;
static uint32_t last_interval_ms;
static uint32_t max_interval_ms;
static uint32_t late_intervals;

void SpeedControl_GetTiming(uint32_t *last_ms, uint32_t *max_ms, uint32_t *late)
{
    *last_ms = last_interval_ms;
    *max_ms = max_interval_ms;
    *late = late_intervals;
}

static bool motor_pi_enabled = true;
static bool motor_encoder_fault = false;

void SpeedControl_Init(void)
{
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
}

void SpeedControl_ResetCounts(void)
{
    for (int i = 0; i < 4; i++)
    {
        encoder_total[i] = 0;
        encoder_delta[i] = 0;
        encoder_previous_count[i] =
            (uint16_t)__HAL_TIM_GET_COUNTER(motor_encoder_timer[i]);
    }
    encoder_update_ms = HAL_GetTick();
}

void SpeedControl_Stop(void)
{
    for (int i = 0; i < 4; i++)
    {
        motor_pi_integral[i] = 0.0f;
        motor_target_rpm[i] = 0;
        motor_pi_pwm[i] = 0;
        encoder_no_pulse_ms[i] = 0;
        motor_last_direction[i] = 0;
    }
}

bool SpeedControl_IsClosedLoop(void)
{
    return motor_pi_enabled;
}

bool SpeedControl_HasFault(void)
{
    return motor_encoder_fault;
}

bool SpeedControl_HasCalibration(void)
{
    for (int i = 0; i < 4; i++)
    {
        if (motor_encoder_cpr[i] == 0U)
        {
            return false;
        }
    }
    return true;
}

void SpeedControl_SetClosedLoop(bool enabled)
{
    SpeedControl_Stop();
    motor_pi_enabled = enabled;
    motor_encoder_fault = false;
}

bool SpeedControl_Update(const int16_t requested_rpm[4],
                         void (*set_power)(uint8_t, int16_t))
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - encoder_update_ms;

    if (elapsed < ENCODER_SAMPLE_MS)
    {
        return false;
    }

    encoder_update_ms = now;

    last_interval_ms = elapsed;
    if (elapsed > max_interval_ms)
    {
        max_interval_ms = elapsed;
    }
    if (elapsed > ENCODER_SAMPLE_MS + 5U)
    {
        late_intervals++;
    }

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
    if (!motor_pi_enabled || motor_encoder_fault)
    {
        return false;
    }

    /* 3. Four independent PI controllers */
    for (int i = 0; i < 4; i++)
    {
        int32_t requested = requested_rpm[i];

        if (requested == 0)
        {
            motor_pi_integral[i] = 0;
            motor_target_rpm[i] = 0;
            motor_pi_pwm[i] = 0;

            encoder_no_pulse_ms[i] = 0;
            motor_last_direction[i] = 0;

            set_power((uint8_t)i, 0);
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
        float target_rpm = (float)requested;

        motor_target_rpm[i] =
            (uint16_t)(target_rpm + 0.5f);

        if (target_rpm < 5.0f)
        {
            encoder_no_pulse_ms[i] = 0;
            motor_pi_integral[i] = 0;
            motor_pi_pwm[i] = 0;
            set_power((uint8_t)i, 0);
            continue;
        }

        /* 4. Encoder failure protection */
        if (target_rpm >= 40.0f && magnitude[i] == 0)
        {
            encoder_no_pulse_ms[i] += elapsed;
        }
        else
        {
            encoder_no_pulse_ms[i] = 0;
        }

        if (encoder_no_pulse_ms[i] >=
            PI_NO_PULSE_TIMEOUT_MS)
        {
            motor_encoder_fault = true;
            return true;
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
            target_rpm / FEEDFORWARD_REFERENCE_RPM;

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
        set_power(
            (uint8_t)i,
            (int16_t)(direction * pwm));
    }
    return false;
}

int SpeedControl_FormatStatus(char *response, size_t capacity)
{
    return snprintf(
        response, capacity,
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
}
