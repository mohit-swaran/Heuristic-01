/*
 * motor_cal.c
 *
 *  Created on: Dec 2, 2026
 *      Author: mohit
 */

#include "motor_cal.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* Scaled for TIM3 Period = 4799 (0..4799) */
#define PWM_CAL_MAX         ((int16_t)MAX_PWM)   /* 4799 */
#define PWM_CAL_START       0
#define PWM_STEP_LOW        1                    /* Fine step on 0..4799 to catch startup */
#define PWM_STEP_HIGH       150                  /* Step size for upper range sweep */
#define STEP_DWELL_MS       200                  /* Dwell time per step */
#define CONFIRM_STEPS       2                    /* Consecutive steps showing encoder motion */
#define MIN_VALID_DELTA     3                    /* Min encoder tick change per dwell window */
#define SPEED_SAT_RATIO     0.97f                /* Early stop if speed gain flattens near top */
#define SETTLE_TICKS_REQ    3                    /* Quiet cycles at 0 PWM before next phase */
#define SETTLE_MAX_TICKS    15                   /* Max wait (~3.0s at 200ms) before forcing next phase */

typedef enum {
    CAL_IDLE = 0,
    CAL_A_FWD_LOW,
    CAL_A_FWD_HIGH,
    CAL_A_FWD_TO_REV_PAUSE,
    CAL_A_REV_LOW,
    CAL_A_REV_HIGH,
    CAL_A_TO_B_PAUSE,
    CAL_B_FWD_LOW,
    CAL_B_FWD_HIGH,
    CAL_B_FWD_TO_REV_PAUSE,
    CAL_B_REV_LOW,
    CAL_B_REV_HIGH,
    CAL_FINISHED
} motor_cal_state_t;

volatile wheel_pwm_bounds_t g_wheelA_cal = {
    .pwm_min = 0,
    .pwm_max = PWM_CAL_MAX,
    .max_ticks_per_sec = 0.0f,
    .rev_min = 0,
    .rev_max = PWM_CAL_MAX,
    .max_rev_ticks_per_sec = 0.0f
};

volatile wheel_pwm_bounds_t g_wheelB_cal = {
    .pwm_min = 0,
    .pwm_max = PWM_CAL_MAX,
    .max_ticks_per_sec = 0.0f,
    .rev_min = 0,
    .rev_max = PWM_CAL_MAX,
    .max_rev_ticks_per_sec = 0.0f
};

volatile bool g_cal_done = false;

static void Cal_StopAllMotors(void)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
}

/* Helper: set forward or reverse direction for Motor A only; keep Motor B off */
static void Cal_SetMotorA_Dir(int16_t pwm, bool reverse)
{
    if (pwm < 0) pwm = 0;
    if (pwm > PWM_CAL_MAX) pwm = PWM_CAL_MAX;

    /* Motor B completely off */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);

    /* Motor A forward or reverse */
    if (!reverse) {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, (uint32_t)pwm);
}

/* Helper: set forward or reverse direction for Motor B only; keep Motor A off */
static void Cal_SetMotorB_Dir(int16_t pwm, bool reverse)
{
    if (pwm < 0) pwm = 0;
    if (pwm > PWM_CAL_MAX) pwm = PWM_CAL_MAX;

    /* Motor A completely off */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);

    /* Motor B forward or reverse */
    if (!reverse) {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint32_t)pwm);
}

void vMotorPwmCalibrateTask(void *parameters)
{
    (void)parameters;

    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

    Cal_StopAllMotors();
    g_cal_done = false;

    const float dt = (float)STEP_DWELL_MS / 1000.0f;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(STEP_DWELL_MS);

    int16_t prev_cntA = (int16_t)__HAL_TIM_GET_COUNTER(&htim5);
    int16_t prev_cntB = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);

    motor_cal_state_t state = CAL_IDLE;
    int16_t cur_pwm = PWM_CAL_START;
    uint8_t hit_streak = 0;
    uint8_t quiet_ticks = 0;
    uint8_t pause_ticks = 0;
    float peak_tps = 0.0f;
    float prev_tps = 0.0f;

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        int16_t cntA = (int16_t)__HAL_TIM_GET_COUNTER(&htim5);
        int16_t cntB = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);

        int16_t deltaA = prev_cntA - cntA;
        int16_t deltaB = prev_cntB - cntB;
        prev_cntA = cntA;
        prev_cntB = cntB;

        float tpsA = (float)abs(deltaA) / dt;
        float tpsB = (float)abs(deltaB) / dt;

        switch (state)
        {
            case CAL_IDLE:
                Cal_StopAllMotors();
                cur_pwm = PWM_CAL_START;
                hit_streak = 0;
                quiet_ticks = 0;
                pause_ticks = 0;
                peak_tps = 0.0f;
                prev_tps = 0.0f;
                state = CAL_A_FWD_LOW;
                break;

            /* --- Motor A Forward Low --- */
            case CAL_A_FWD_LOW:
                Cal_SetMotorA_Dir(cur_pwm, false);

                if ((cur_pwm > 0) && (abs(deltaA) >= MIN_VALID_DELTA)) {
                    hit_streak++;
                    if (hit_streak >= CONFIRM_STEPS) {
                        int16_t start_pwm = cur_pwm - (int16_t)((CONFIRM_STEPS - 1) * PWM_STEP_LOW);
                        if (start_pwm < 1) start_pwm = 1;

                        g_wheelA_cal.pwm_min = start_pwm;
                        peak_tps = tpsA;
                        prev_tps = tpsA;
                        hit_streak = 0;
                        cur_pwm = start_pwm + PWM_STEP_HIGH;
                        if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                        state = CAL_A_FWD_HIGH;
                        break;
                    }
                } else {
                    hit_streak = 0;
                }

                if (cur_pwm >= PWM_CAL_MAX) {
                    g_wheelA_cal.pwm_min = PWM_CAL_MAX;
                    g_wheelA_cal.pwm_max = PWM_CAL_MAX;
                    Cal_StopAllMotors();
                    cur_pwm = PWM_CAL_START;
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    state = CAL_A_FWD_TO_REV_PAUSE;
                } else {
                    cur_pwm += PWM_STEP_LOW;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            /* --- Motor A Forward High --- */
            case CAL_A_FWD_HIGH:
                Cal_SetMotorA_Dir(cur_pwm, false);

                if (tpsA > peak_tps) peak_tps = tpsA;

                bool satAFwd = (cur_pwm > (PWM_CAL_MAX / 2)) &&
                               (peak_tps > 1.0f) &&
                               (tpsA <= prev_tps * SPEED_SAT_RATIO) &&
                               (cur_pwm > g_wheelA_cal.pwm_min + PWM_STEP_HIGH);

                if (satAFwd || cur_pwm >= PWM_CAL_MAX) {
                    g_wheelA_cal.pwm_max = satAFwd ? (cur_pwm - PWM_STEP_HIGH) : PWM_CAL_MAX;
                    if (g_wheelA_cal.pwm_max < g_wheelA_cal.pwm_min) {
                        g_wheelA_cal.pwm_max = g_wheelA_cal.pwm_min;
                    }
                    g_wheelA_cal.max_ticks_per_sec = peak_tps;

                    Cal_StopAllMotors();
                    cur_pwm = PWM_CAL_START;
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    peak_tps = 0.0f;
                    prev_tps = 0.0f;
                    state = CAL_A_FWD_TO_REV_PAUSE;
                } else {
                    prev_tps = tpsA;
                    cur_pwm += PWM_STEP_HIGH;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            /* --- Wait for Motor A to come to a stop before Reverse --- */
            case CAL_A_FWD_TO_REV_PAUSE:
                Cal_StopAllMotors();
                cur_pwm = PWM_CAL_START;
                pause_ticks++;
                if (abs(deltaA) < MIN_VALID_DELTA) {
                    quiet_ticks++;
                } else {
                    quiet_ticks = 0;
                }
                if ((quiet_ticks >= SETTLE_TICKS_REQ) || (pause_ticks >= SETTLE_MAX_TICKS)) {
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    state = CAL_A_REV_LOW;
                }
                break;

            /* --- Motor A Reverse Low --- */
            case CAL_A_REV_LOW:
                Cal_SetMotorA_Dir(cur_pwm, true);

                if ((cur_pwm > 0) && (abs(deltaA) >= MIN_VALID_DELTA)) {
                    hit_streak++;
                    if (hit_streak >= CONFIRM_STEPS) {
                        int16_t start_pwm = cur_pwm - (int16_t)((CONFIRM_STEPS - 1) * PWM_STEP_LOW);
                        if (start_pwm < 1) start_pwm = 1;

                        g_wheelA_cal.rev_min = start_pwm;
                        peak_tps = tpsA;
                        prev_tps = tpsA;
                        hit_streak = 0;
                        cur_pwm = start_pwm + PWM_STEP_HIGH;
                        if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                        state = CAL_A_REV_HIGH;
                        break;
                    }
                } else {
                    hit_streak = 0;
                }

                if (cur_pwm >= PWM_CAL_MAX) {
                    g_wheelA_cal.rev_min = PWM_CAL_MAX;
                    g_wheelA_cal.rev_max = PWM_CAL_MAX;
                    Cal_StopAllMotors();
                    cur_pwm = PWM_CAL_START;
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    state = CAL_A_TO_B_PAUSE;
                } else {
                    cur_pwm += PWM_STEP_LOW;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            /* --- Motor A Reverse High --- */
            case CAL_A_REV_HIGH:
                Cal_SetMotorA_Dir(cur_pwm, true);

                if (tpsA > peak_tps) peak_tps = tpsA;

                bool satARev = (cur_pwm > (PWM_CAL_MAX / 2)) &&
                               (peak_tps > 1.0f) &&
                               (tpsA <= prev_tps * SPEED_SAT_RATIO) &&
                               (cur_pwm > g_wheelA_cal.rev_min + PWM_STEP_HIGH);

                if (satARev || cur_pwm >= PWM_CAL_MAX) {
                    g_wheelA_cal.rev_max = satARev ? (cur_pwm - PWM_STEP_HIGH) : PWM_CAL_MAX;
                    if (g_wheelA_cal.rev_max < g_wheelA_cal.rev_min) {
                        g_wheelA_cal.rev_max = g_wheelA_cal.rev_min;
                    }
                    g_wheelA_cal.max_rev_ticks_per_sec = peak_tps;

                    Cal_StopAllMotors();
                    cur_pwm = PWM_CAL_START;
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    peak_tps = 0.0f;
                    prev_tps = 0.0f;
                    state = CAL_A_TO_B_PAUSE;
                } else {
                    prev_tps = tpsA;
                    cur_pwm += PWM_STEP_HIGH;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            /* --- Wait for Motor A to settle before Motor B --- */
            case CAL_A_TO_B_PAUSE:
                Cal_StopAllMotors();
                cur_pwm = PWM_CAL_START;
                pause_ticks++;
                if (abs(deltaA) < MIN_VALID_DELTA) {
                    quiet_ticks++;
                } else {
                    quiet_ticks = 0;
                }
                if ((quiet_ticks >= SETTLE_TICKS_REQ) || (pause_ticks >= SETTLE_MAX_TICKS)) {
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    peak_tps = 0.0f;
                    prev_tps = 0.0f;
                    state = CAL_B_FWD_LOW;
                }
                break;

            /* --- Motor B Forward Low --- */
            case CAL_B_FWD_LOW:
                Cal_SetMotorB_Dir(cur_pwm, false);

                if ((cur_pwm > 0) && (abs(deltaB) >= MIN_VALID_DELTA)) {
                    hit_streak++;
                    if (hit_streak >= CONFIRM_STEPS) {
                        int16_t start_pwm = cur_pwm - (int16_t)((CONFIRM_STEPS - 1) * PWM_STEP_LOW);
                        if (start_pwm < 1) start_pwm = 1;

                        g_wheelB_cal.pwm_min = start_pwm;
                        peak_tps = tpsB;
                        prev_tps = tpsB;
                        hit_streak = 0;
                        cur_pwm = start_pwm + PWM_STEP_HIGH;
                        if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                        state = CAL_B_FWD_HIGH;
                        break;
                    }
                } else {
                    hit_streak = 0;
                }

                if (cur_pwm >= PWM_CAL_MAX) {
                    g_wheelB_cal.pwm_min = PWM_CAL_MAX;
                    g_wheelB_cal.pwm_max = PWM_CAL_MAX;
                    Cal_StopAllMotors();
                    cur_pwm = PWM_CAL_START;
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    state = CAL_B_FWD_TO_REV_PAUSE;
                } else {
                    cur_pwm += PWM_STEP_LOW;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            /* --- Motor B Forward High --- */
            case CAL_B_FWD_HIGH:
                Cal_SetMotorB_Dir(cur_pwm, false);

                if (tpsB > peak_tps) peak_tps = tpsB;

                bool satBFwd = (cur_pwm > (PWM_CAL_MAX / 2)) &&
                               (peak_tps > 1.0f) &&
                               (tpsB <= prev_tps * SPEED_SAT_RATIO) &&
                               (cur_pwm > g_wheelB_cal.pwm_min + PWM_STEP_HIGH);

                if (satBFwd || cur_pwm >= PWM_CAL_MAX) {
                    g_wheelB_cal.pwm_max = satBFwd ? (cur_pwm - PWM_STEP_HIGH) : PWM_CAL_MAX;
                    if (g_wheelB_cal.pwm_max < g_wheelB_cal.pwm_min) {
                        g_wheelB_cal.pwm_max = g_wheelB_cal.pwm_min;
                    }
                    g_wheelB_cal.max_ticks_per_sec = peak_tps;

                    Cal_StopAllMotors();
                    cur_pwm = PWM_CAL_START;
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    peak_tps = 0.0f;
                    prev_tps = 0.0f;
                    state = CAL_B_FWD_TO_REV_PAUSE;
                } else {
                    prev_tps = tpsB;
                    cur_pwm += PWM_STEP_HIGH;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            /* --- Wait for Motor B to come to a stop before Reverse --- */
            case CAL_B_FWD_TO_REV_PAUSE:
                Cal_StopAllMotors();
                cur_pwm = PWM_CAL_START;
                pause_ticks++;
                if (abs(deltaB) < MIN_VALID_DELTA) {
                    quiet_ticks++;
                } else {
                    quiet_ticks = 0;
                }
                if ((quiet_ticks >= SETTLE_TICKS_REQ) || (pause_ticks >= SETTLE_MAX_TICKS)) {
                    hit_streak = 0;
                    quiet_ticks = 0;
                    pause_ticks = 0;
                    state = CAL_B_REV_LOW;
                }
                break;

            /* --- Motor B Reverse Low --- */
            case CAL_B_REV_LOW:
                Cal_SetMotorB_Dir(cur_pwm, true);

                if ((cur_pwm > 0) && (abs(deltaB) >= MIN_VALID_DELTA)) {
                    hit_streak++;
                    if (hit_streak >= CONFIRM_STEPS) {
                        int16_t start_pwm = cur_pwm - (int16_t)((CONFIRM_STEPS - 1) * PWM_STEP_LOW);
                        if (start_pwm < 1) start_pwm = 1;

                        g_wheelB_cal.rev_min = start_pwm;
                        peak_tps = tpsB;
                        prev_tps = tpsB;
                        hit_streak = 0;
                        cur_pwm = start_pwm + PWM_STEP_HIGH;
                        if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                        state = CAL_B_REV_HIGH;
                        break;
                    }
                } else {
                    hit_streak = 0;
                }

                if (cur_pwm >= PWM_CAL_MAX) {
                    g_wheelB_cal.rev_min = PWM_CAL_MAX;
                    g_wheelB_cal.rev_max = PWM_CAL_MAX;
                    Cal_StopAllMotors();
                    state = CAL_FINISHED;
                } else {
                    cur_pwm += PWM_STEP_LOW;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            /* --- Motor B Reverse High --- */
            case CAL_B_REV_HIGH:
                Cal_SetMotorB_Dir(cur_pwm, true);

                if (tpsB > peak_tps) peak_tps = tpsB;

                bool satBRev = (cur_pwm > (PWM_CAL_MAX / 2)) &&
                               (peak_tps > 1.0f) &&
                               (tpsB <= prev_tps * SPEED_SAT_RATIO) &&
                               (cur_pwm > g_wheelB_cal.rev_min + PWM_STEP_HIGH);

                if (satBRev || cur_pwm >= PWM_CAL_MAX) {
                    g_wheelB_cal.rev_max = satBRev ? (cur_pwm - PWM_STEP_HIGH) : PWM_CAL_MAX;
                    if (g_wheelB_cal.rev_max < g_wheelB_cal.rev_min) {
                        g_wheelB_cal.rev_max = g_wheelB_cal.rev_min;
                    }
                    g_wheelB_cal.max_rev_ticks_per_sec = peak_tps;

                    Cal_StopAllMotors();
                    state = CAL_FINISHED;
                } else {
                    prev_tps = tpsB;
                    cur_pwm += PWM_STEP_HIGH;
                    if (cur_pwm > PWM_CAL_MAX) cur_pwm = PWM_CAL_MAX;
                }
                break;

            case CAL_FINISHED:
            default:
                Cal_StopAllMotors();
                if (!g_cal_done) {
                    g_cal_done = true;
                    printf(">calState:%d>minA:%d>maxA:%d>revMinA:%d>revMaxA:%d>minB:%d>maxB:%d>revMinB:%d>revMaxB:%d\r\n",
                           (int)state,
                           (int)g_wheelA_cal.pwm_min,
                           (int)g_wheelA_cal.pwm_max,
                           (int)g_wheelA_cal.rev_min,
                           (int)g_wheelA_cal.rev_max,
                           (int)g_wheelB_cal.pwm_min,
                           (int)g_wheelB_cal.pwm_max,
                           (int)g_wheelB_cal.rev_min,
                           (int)g_wheelB_cal.rev_max);
                }
                vTaskDelay(pdMS_TO_TICKS(250));
                continue;
        }

        printf(">calState:%d>pwm:%d>tpsA:%.1f>tpsB:%.1f>cntA:%ld>cntB:%ld\r\n",
               (int)state,
               (int)cur_pwm,
               tpsA,
               tpsB,
               (long)cntA,
               (long)cntB);
    }
}
