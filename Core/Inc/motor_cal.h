/*
 * motor_cal.h
 *
 *  Created on: Dec 2, 2026
 *      Author: mohit
 */

#ifndef INC_MOTOR_CAL_H_
#define INC_MOTOR_CAL_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"
#include "robot_config.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t pwm_min;              /* Forward start PWM (0..MAX_PWM) */
    int16_t pwm_max;              /* Forward upper PWM (0..MAX_PWM) */
    float   max_ticks_per_sec;    /* Peak forward speed observed during cal */
    int16_t rev_min;              /* Reverse start PWM (0..MAX_PWM) */
    int16_t rev_max;              /* Reverse upper PWM (0..MAX_PWM) */
    float   max_rev_ticks_per_sec;/* Peak reverse speed observed during cal */
} wheel_pwm_bounds_t;

extern volatile wheel_pwm_bounds_t g_wheelA_cal;
extern volatile wheel_pwm_bounds_t g_wheelB_cal;
extern volatile bool g_cal_done;

void vMotorPwmCalibrateTask(void *parameters);

#ifdef __cplusplus
}
#endif

#endif /* INC_MOTOR_CAL_H_ */
