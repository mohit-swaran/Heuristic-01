/*
 * motor_cal.c
 *
 *  Created on: Dec 2, 2026
 *      Author: mohit
 */

#include "motor_cal.h"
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

typedef struct {
    motor_cal_state_t state;
    int16_t cur_pwm;
    uint8_t hit_streak;
    uint8_t quiet_ticks;
    uint8_t pause_ticks;
    float peak_tps;
    float prev_tps;
} cal_ctx_t;

/* --- Calibration Results (.bss for debugger inspection) --- */
/* Motor A measured PWM bounds [TIM3 counts, ticks/s] | W: vMotorPwmCalibrateTask | R: vMotorPwmCalibrateTask */
static volatile wheel_pwm_bounds_t g_wheelA_cal = {
    .pwm_min = 0,
    .pwm_max = PWM_CAL_MAX,
    .max_ticks_per_sec = 0.0f,
    .rev_min = 0,
    .rev_max = PWM_CAL_MAX,
    .max_rev_ticks_per_sec = 0.0f
};

/* Motor B measured PWM bounds [TIM3 counts, ticks/s] | W: vMotorPwmCalibrateTask | R: vMotorPwmCalibrateTask */
static volatile wheel_pwm_bounds_t g_wheelB_cal = {
    .pwm_min = 0,
    .pwm_max = PWM_CAL_MAX,
    .max_ticks_per_sec = 0.0f,
    .rev_min = 0,
    .rev_max = PWM_CAL_MAX,
    .max_rev_ticks_per_sec = 0.0f
};

static volatile bool g_cal_done = false; /* Calibration sequence completed flag | W: vMotorPwmCalibrateTask | R: vMotorPwmCalibrateTask */

static void Cal_StopAllMotors(void)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
}

/* Drive Motor A (!is_b) or Motor B (is_b) in forward/reverse while keeping the other off.
 * Matches Move_MotorA (fwd: AIN1=SET, AIN2=RESET) and Move_MotorB (fwd: BIN1=RESET, BIN2=SET). */
static void Cal_SetMotorDir(bool is_b, int16_t pwm, bool reverse)
{
    if (pwm < 0) pwm = 0;
    if (pwm > PWM_CAL_MAX) pwm = PWM_CAL_MAX;

    if (!is_b) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);

        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, reverse ? GPIO_PIN_RESET : GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, reverse ? GPIO_PIN_SET : GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, (uint32_t)pwm);
    } else {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);

        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, reverse ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, reverse ? GPIO_PIN_RESET : GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint32_t)pwm);
    }
}

static void Cal_ResetSweepCounters(cal_ctx_t *ctx)
{
    ctx->cur_pwm = PWM_CAL_START;
    ctx->hit_streak = 0;
    ctx->quiet_ticks = 0;
    ctx->pause_ticks = 0;
    ctx->peak_tps = 0.0f;
    ctx->prev_tps = 0.0f;
}

static void Cal_StepLow(cal_ctx_t *ctx, bool is_b, bool reverse,
                        int16_t delta, float tps,
                        volatile int16_t *out_min, volatile int16_t *out_max,
                        motor_cal_state_t next_high, motor_cal_state_t next_fail)
{
    Cal_SetMotorDir(is_b, ctx->cur_pwm, reverse);

    if ((ctx->cur_pwm > 0) && (abs(delta) >= MIN_VALID_DELTA)) {
        ctx->hit_streak++;
        if (ctx->hit_streak >= CONFIRM_STEPS) {
            int16_t start_pwm = ctx->cur_pwm - (int16_t)((CONFIRM_STEPS - 1) * PWM_STEP_LOW);
            if (start_pwm < 1) start_pwm = 1;

            *out_min = start_pwm;
            ctx->peak_tps = tps;
            ctx->prev_tps = tps;
            ctx->hit_streak = 0;
            ctx->cur_pwm = start_pwm + PWM_STEP_HIGH;
            if (ctx->cur_pwm > PWM_CAL_MAX) ctx->cur_pwm = PWM_CAL_MAX;
            ctx->state = next_high;
            return;
        }
    } else {
        ctx->hit_streak = 0;
    }

    if (ctx->cur_pwm >= PWM_CAL_MAX) {
        *out_min = PWM_CAL_MAX;
        *out_max = PWM_CAL_MAX;
        Cal_StopAllMotors();
        Cal_ResetSweepCounters(ctx);
        ctx->state = next_fail;
    } else {
        ctx->cur_pwm += PWM_STEP_LOW;
        if (ctx->cur_pwm > PWM_CAL_MAX) ctx->cur_pwm = PWM_CAL_MAX;
    }
}

static void Cal_StepHigh(cal_ctx_t *ctx, bool is_b, bool reverse, float tps,
                         volatile int16_t *out_min, volatile int16_t *out_max,
                         volatile float *out_peak_tps, motor_cal_state_t next_state)
{
    Cal_SetMotorDir(is_b, ctx->cur_pwm, reverse);

    if (tps > ctx->peak_tps) ctx->peak_tps = tps;

    bool saturated = (ctx->cur_pwm > (PWM_CAL_MAX / 2)) &&
                     (ctx->peak_tps > 1.0f) &&
                     (tps <= ctx->prev_tps * SPEED_SAT_RATIO) &&
                     (ctx->cur_pwm > *out_min + PWM_STEP_HIGH);

    if (saturated || ctx->cur_pwm >= PWM_CAL_MAX) {
        int16_t max_pwm = saturated ? (ctx->cur_pwm - PWM_STEP_HIGH) : PWM_CAL_MAX;
        if (max_pwm < *out_min) max_pwm = *out_min;
        *out_max = max_pwm;
        *out_peak_tps = ctx->peak_tps;

        Cal_StopAllMotors();
        Cal_ResetSweepCounters(ctx);
        ctx->state = next_state;
    } else {
        ctx->prev_tps = tps;
        ctx->cur_pwm += PWM_STEP_HIGH;
        if (ctx->cur_pwm > PWM_CAL_MAX) ctx->cur_pwm = PWM_CAL_MAX;
    }
}

static void Cal_StepPause(cal_ctx_t *ctx, int16_t delta, motor_cal_state_t next_state)
{
    Cal_StopAllMotors();
    ctx->cur_pwm = PWM_CAL_START;
    ctx->pause_ticks++;
    if (abs(delta) < MIN_VALID_DELTA) {
        ctx->quiet_ticks++;
    } else {
        ctx->quiet_ticks = 0;
    }
    if ((ctx->quiet_ticks >= SETTLE_TICKS_REQ) || (ctx->pause_ticks >= SETTLE_MAX_TICKS)) {
        Cal_ResetSweepCounters(ctx);
        ctx->state = next_state;
    }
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

    cal_ctx_t ctx = { .state = CAL_IDLE };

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

        switch (ctx.state)
        {
            case CAL_IDLE:
                Cal_StopAllMotors();
                Cal_ResetSweepCounters(&ctx);
                ctx.state = CAL_A_FWD_LOW;
                break;

            case CAL_A_FWD_LOW:
                Cal_StepLow(&ctx, false, false, deltaA, tpsA,
                            &g_wheelA_cal.pwm_min, &g_wheelA_cal.pwm_max,
                            CAL_A_FWD_HIGH, CAL_A_FWD_TO_REV_PAUSE);
                break;

            case CAL_A_FWD_HIGH:
                Cal_StepHigh(&ctx, false, false, tpsA,
                             &g_wheelA_cal.pwm_min, &g_wheelA_cal.pwm_max,
                             &g_wheelA_cal.max_ticks_per_sec, CAL_A_FWD_TO_REV_PAUSE);
                break;

            case CAL_A_FWD_TO_REV_PAUSE:
                Cal_StepPause(&ctx, deltaA, CAL_A_REV_LOW);
                break;

            case CAL_A_REV_LOW:
                Cal_StepLow(&ctx, false, true, deltaA, tpsA,
                            &g_wheelA_cal.rev_min, &g_wheelA_cal.rev_max,
                            CAL_A_REV_HIGH, CAL_A_TO_B_PAUSE);
                break;

            case CAL_A_REV_HIGH:
                Cal_StepHigh(&ctx, false, true, tpsA,
                             &g_wheelA_cal.rev_min, &g_wheelA_cal.rev_max,
                             &g_wheelA_cal.max_rev_ticks_per_sec, CAL_A_TO_B_PAUSE);
                break;

            case CAL_A_TO_B_PAUSE:
                Cal_StepPause(&ctx, deltaA, CAL_B_FWD_LOW);
                break;

            case CAL_B_FWD_LOW:
                Cal_StepLow(&ctx, true, false, deltaB, tpsB,
                            &g_wheelB_cal.pwm_min, &g_wheelB_cal.pwm_max,
                            CAL_B_FWD_HIGH, CAL_B_FWD_TO_REV_PAUSE);
                break;

            case CAL_B_FWD_HIGH:
                Cal_StepHigh(&ctx, true, false, tpsB,
                             &g_wheelB_cal.pwm_min, &g_wheelB_cal.pwm_max,
                             &g_wheelB_cal.max_ticks_per_sec, CAL_B_FWD_TO_REV_PAUSE);
                break;

            case CAL_B_FWD_TO_REV_PAUSE:
                Cal_StepPause(&ctx, deltaB, CAL_B_REV_LOW);
                break;

            case CAL_B_REV_LOW:
                Cal_StepLow(&ctx, true, true, deltaB, tpsB,
                            &g_wheelB_cal.rev_min, &g_wheelB_cal.rev_max,
                            CAL_B_REV_HIGH, CAL_FINISHED);
                break;

            case CAL_B_REV_HIGH:
                Cal_StepHigh(&ctx, true, true, tpsB,
                             &g_wheelB_cal.rev_min, &g_wheelB_cal.rev_max,
                             &g_wheelB_cal.max_rev_ticks_per_sec, CAL_FINISHED);
                break;

            case CAL_FINISHED:
            default:
                Cal_StopAllMotors();
                if (!g_cal_done) {
                    g_cal_done = true;
                    printf(">calState:%d>minA:%d>maxA:%d>revMinA:%d>revMaxA:%d>minB:%d>maxB:%d>revMinB:%d>revMaxB:%d\r\n",
                           (int)ctx.state,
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
               (int)ctx.state,
               (int)ctx.cur_pwm,
               tpsA,
               tpsB,
               (long)cntA,
               (long)cntB);
    }
}
