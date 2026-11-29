#ifndef DREAM_CHASER_SERVO_PWM_H
#define DREAM_CHASER_SERVO_PWM_H

#include <stdbool.h>

/* TIM5, TIM9 and TIM12 count microseconds. CCR=0 and CCR=ARR+1
 * represent constant low and constant high in PWM mode 1. */
#define SERVO_PWM_FRAME_US 20000

static inline bool ServoPulse_FitsFrame(long us)
{
    return us >= 0 && us <= SERVO_PWM_FRAME_US;
}

#endif
