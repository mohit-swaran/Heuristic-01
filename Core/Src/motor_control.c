/**
  ******************************************************************************
  * @file           : motor_control.c
  * @brief          : Motor PWM Drivers, Encoder Delta Reader, PID Controllers,
  *                   Inverse Kinematics, and Odometry Integration.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "motor_control.h"

/* --- PID Controllers --- */
/* Right wheel velocity PID [PWM] | W: main_task (pA/iA/dA/P), vMotorController | R: vMotorController */
PID_Controller_t speed_pid_A = {
    .Kp = 3.0f,
    .Ki = 3.0f,
    .Kd = 0.0f,

    .integral = 0.0f,     /* Output-unit integral term (PWM counts) */
    .prev_error = 0.0f,
    .max_integral = 4500.0f,
    .max_output = 4799.0f,
    .i_zone = 0.0f
};

/* Left wheel velocity PID [PWM] | W: main_task (pB/iB/dB/P), vMotorController | R: vMotorController */
PID_Controller_t speed_pid_B = {
    .Kp = 3.0f,
    .Ki = 3.0f,
    .Kd = 0.0f,

    .integral = 0.0f,     /* Output-unit integral term (PWM counts) */
    .prev_error = 0.0f,
    .max_integral = 4500.0f,
    .max_output = 4799.0f,
    .i_zone = 0.0f
};

/* Lateral wall-centering PID [rad/s] | W: main_task (wp/wi/wd), compute_wall_pid_velocity | R: compute_wall_pid_velocity */
PID_Controller_t wall_pid = {
    .Kp = 0.05f,    // Proportional: How aggressively to turn towards the center
    .Ki = 0.0001f,  // Integral: Closes steady-state gaps
    .Kd = 0.01f,    // Derivative: Dampens oscillations (acts like heading correction)

    .integral = 0.0f,     /* Output-unit integral term (rad/s) */
    .prev_error = 0.0f,
    .max_integral = 0.5f,
    .max_output = 2.0f, // Max turn rate in rad/s
    .i_zone = 0.0f
};

/* Outer IMU heading PID [m/s trim] | W: main_task (hp/hi/hkd), vHeadingTestTask | R: vHeadingTestTask */
PID_Controller_t heading_pid = {
    .Kp = 0.20f,          /* Proportional gain (m/s per rad) */
    .Ki = 0.12f,          /* Integral gain (m/s per rad*s) */
    .Kd = 0.016f,         /* Gyro-rate damping gain (m/s per rad/s) */
    .integral = 0.0f,     /* Output-unit integral term (m/s) */
    .prev_error = 0.0f,
    .max_integral = 0.04f,/* Max integral trim (m/s), clamped post-Ki */
    .max_output = 0.12f,  /* Max speed trim (m/s); keeps both wheels forward at 0.20 m/s base */
    .i_zone = 0.1745f     /* Freeze integral outside +-10 deg (preserves learned bias across turns) */
};

/* --- Odometry, Safety & Mode Flags --- */
robot_pose_t robot_pose = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}; /* Fused pose (x,y [m], theta [rad], wheel v [m/s], omega [rad/s]) | W: UpdateOdometry, Reset_Odometry | R: imu_task, vTelemetryTask */
volatile bool motors_armed = false;                       /* Master motor arm gate | W: main_task, xOrientationCheckTask, ota_receiver.c | R: vMotorController, vHeadingTestTask, vTelemetryTask, main_task */
volatile bool joystick_mode = false;                      /* Manual joystick override active | W: main_task, ota_receiver.c | R: vJoystickTask, vLocalNavigationTask, vHeadingTestTask, vTelemetryTask, main_task */
volatile uint8_t reset_odom_flag = 0;                     /* Pending odometry zero request | W: main_task (odr,1), Reset_Odometry | R: vMotorController */

/* Functions -----------------------------------------------------------------*/

EncoderDeltas_t Read_Encoder_Deltas(void) {
    static uint16_t prev_cntA = 0; /* Last TIM5 count for delta wrap [ticks] | W: Read_Encoder_Deltas | R: Read_Encoder_Deltas */
    static uint16_t prev_cntB = 0; /* Last TIM2 count for delta wrap [ticks] | W: Read_Encoder_Deltas | R: Read_Encoder_Deltas */

    // Read counter as uint16_t matching timer register
    uint16_t current_cntA = (uint16_t)__HAL_TIM_GET_COUNTER(&htim5);
    uint16_t current_cntB = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

    EncoderDeltas_t deltas;
    // Unsigned subtraction correctly handles overflow across 0/65535 bounds
    deltas.deltaA = (int16_t)(prev_cntA - current_cntA);
    deltas.deltaB = (int16_t)(prev_cntB - current_cntB);

    prev_cntA = current_cntA;
    prev_cntB = current_cntB;

    return deltas;
}

void Reset_PID(PID_Controller_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

float Compute_PID(PID_Controller_t *pid, float error, float dt, const float *measured_rate)
{
    if (dt <= 0.0f) {
        return 0.0f;
    }

    float p_term = pid->Kp * error;

    /* Derivative term: D-on-measurement when measured_rate is provided (e.g. gyro Z rad/s),
     * otherwise standard D-on-error (e.g. wheel speed / wall PID). */
    float d_term;
    if (measured_rate != NULL) {
        d_term = -pid->Kd * (*measured_rate);
    } else {
        d_term = pid->Kd * ((error - pid->prev_error) / dt);
    }

    /* Output-unit integrator with I-zone freeze & conditional anti-windup */
    if (pid->Ki <= 0.0f) {
        pid->integral = 0.0f;
    } else {
        bool in_i_zone = (pid->i_zone <= 0.0f) || (fabsf(error) <= pid->i_zone);
        float unsat_pre = p_term + pid->integral + d_term;
        bool sat_high = (unsat_pre >= pid->max_output) && (error > 0.0f);
        bool sat_low  = (unsat_pre <= -pid->max_output) && (error < 0.0f);
        if (in_i_zone && !sat_high && !sat_low) {
            pid->integral += (pid->Ki * error) * dt;
            pid->integral = ClampFloat(pid->integral, -pid->max_integral, pid->max_integral);
        }
    }

    pid->prev_error = error;

    return ClampFloat(p_term + pid->integral + d_term, -pid->max_output, pid->max_output);
}

float normalize_angle(float angle) {
    while (angle > M_PI)  angle -= 2.0f * M_PI;
    while (angle < -M_PI) angle += 2.0f * M_PI;
    return angle;
}

void UpdateOdometry(int16_t ticksA, int16_t ticksB, float dt,
                    float scaleA, float scaleB,
                    bool use_imu_heading, float imu_heading_rad) {
    if (dt <= 0.0f) return;

    // Convert wheel tick deltas into linear distance traveled (meters) using per-wheel scale
    float ds_A = ((float)ticksA / ENCODER_TICKS_PER_REV) * ((float)M_PI * WHEEL_DIAMETER_M) * scaleA;
    float ds_B = ((float)ticksB / ENCODER_TICKS_PER_REV) * ((float)M_PI * WHEEL_DIAMETER_M) * scaleB;

    // Linear translation (ds) and pure wheel-encoder angular delta
    float ds = 0.5f * (ds_A + ds_B);
    float wheel_dtheta = (ds_A - ds_B) / CHASSIS_LENGTH;

    if (use_imu_heading) {
        float new_theta = normalize_angle(imu_heading_rad);
        float dtheta_imu = normalize_angle(new_theta - robot_pose.theta);
        /* Guard discontinuous resets (e.g. hr,1 or initial IMU lock) against midpoint wrap-around */
        float mid_theta = (fabsf(dtheta_imu) > 0.5f)
                          ? new_theta
                          : normalize_angle(robot_pose.theta + 0.5f * dtheta_imu);
        robot_pose.x += ds * cosf(mid_theta);
        robot_pose.y += ds * sinf(mid_theta);
        robot_pose.theta = new_theta;
    } else {
        float mid_theta = robot_pose.theta + 0.5f * wheel_dtheta;
        robot_pose.x += ds * cosf(mid_theta);
        robot_pose.y += ds * sinf(mid_theta);
        robot_pose.theta = normalize_angle(robot_pose.theta + wheel_dtheta);
    }

    /* Keep v and omega strictly wheel-encoder-based so ZUPT's wheels_stopped check stays gyro-independent */
    robot_pose.v = ds / dt;
    robot_pose.omega = wheel_dtheta / dt;
}

void compute_wall_pid_velocity(float y_err, float dt, float *v_cmd, float *ang_cmd) {
    // 1. SET BASE VELOCITY
    float v_max = 0.5f;

    // 2. APPLY PID CONTROL LAW
    // Calculate steering correction using the PID controller on the lateral error
    float steering_correction = Compute_PID(&wall_pid, y_err, dt, NULL);

    // 3. OUTPUT COMMANDS
    // Slow down the forward velocity when the robot needs to make a sharp turn
    float speed_scaling = 1.0f / (1.0f + 2.0f * fabsf(steering_correction));
    float v_ref = v_max * speed_scaling;

    // Set a minimum floor speed so it doesn't crawl to a complete stop during corrections
    if (v_ref < 0.3f) {
        v_ref = 0.3f;
    }

    *v_cmd = v_ref;
    *ang_cmd = steering_correction;
}

void Reset_Odometry(void) {
    robot_pose.x = 0.0f;
    robot_pose.y = 0.0f;
    robot_pose.theta = 0.0f;
    robot_pose.v = 0.0f;
    robot_pose.omega = 0.0f;

    // Change the variable back to 0 after resetting as requested
    reset_odom_flag = 0;
}

void CalcIK(float v, float ang_v, float *ang_R, float *ang_L)
{
    *ang_R = (v + (ang_v * CHASSIS_LENGTH / 2.0f));
    *ang_L = (v - (ang_v * CHASSIS_LENGTH / 2.0f));
}

static uint32_t MapMagnitudeToPwm(int16_t abs_cmd, float cmd_max, float pwm_min, float pwm_max)
{
    if (abs_cmd <= 0 || cmd_max <= 0.0f) {
        return 0U;
    }

    float norm = ClampFloat((float)abs_cmd / cmd_max, 0.0f, 1.0f);
    float mapped = ClampFloat(pwm_min + norm * (pwm_max - pwm_min), 0.0f, MAX_PWM);
    return (uint32_t)mapped;
}

static void Move_MotorChannel(int16_t magn,
                              GPIO_TypeDef *fwd_port, uint16_t fwd_pin,
                              GPIO_TypeDef *rev_port, uint16_t rev_pin,
                              uint32_t tim_channel,
                              float min_fwd, float max_fwd,
                              float min_rev, float max_rev)
{
    uint32_t pwm_value = 0U;

    if (magn > 0) {
        HAL_GPIO_WritePin(fwd_port, fwd_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(rev_port, rev_pin, GPIO_PIN_RESET);
        pwm_value = MapMagnitudeToPwm(magn, MAGN_FULL_SCALE, min_fwd, max_fwd);
    } else if (magn < 0) {
        HAL_GPIO_WritePin(fwd_port, fwd_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(rev_port, rev_pin, GPIO_PIN_SET);
        pwm_value = MapMagnitudeToPwm((int16_t)(-(int32_t)magn), MAGN_FULL_SCALE, min_rev, max_rev);
    } else {
        HAL_GPIO_WritePin(fwd_port, fwd_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(rev_port, rev_pin, GPIO_PIN_RESET);
    }

    if (pwm_value > 4799U) {
        pwm_value = 4799U;
    }
    __HAL_TIM_SET_COMPARE(&htim3, tim_channel, pwm_value);
}

void Move_MotorA(int16_t magn)
{
    Move_MotorChannel(magn,
                      AIN1_GPIO_Port, AIN1_Pin,
                      AIN2_GPIO_Port, AIN2_Pin,
                      TIM_CHANNEL_3,
                      CAL_MIN_FWD_A, CAL_MAX_FWD_A,
                      CAL_MIN_REV_A, CAL_MAX_REV_A);
}

void Move_MotorB(int16_t magn)
{
    /* Motor B forward polarity is BIN2=SET, BIN1=RESET */
    Move_MotorChannel(magn,
                      BIN2_GPIO_Port, BIN2_Pin,
                      BIN1_GPIO_Port, BIN1_Pin,
                      TIM_CHANNEL_4,
                      CAL_MIN_FWD_B, CAL_MAX_FWD_B,
                      CAL_MIN_REV_B, CAL_MAX_REV_B);
}

float ClampFloat(float val, float min_val, float max_val)
{
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}
float StepSCurveVel(scurve_vel_t *st, float target_vel, float max_accel, float max_jerk, float dt)
{
    if (dt <= 0.0f || max_accel <= 0.0f || max_jerk <= 0.0f) {
        st->vel = target_vel;
        st->accel = 0.0f;
        return st->vel;
    }

    float vel_err = target_vel - st->vel;

    /* Stopping distance at current accel & max_jerk to avoid overshooting target_vel */
    /* Desired acceleration sign toward target_vel */
    float desired_accel = 0.0f;
    if (fabsf(vel_err) > 1e-4f) {
        /* Peak accel needed to decelerate smoothly to zero relative speed within |vel_err| */
        float dir = (vel_err > 0.0f) ? 1.0f : -1.0f;
        float decel_limit = sqrtf(2.0f * max_jerk * fabsf(vel_err));
        float allowed_accel = fminf(max_accel, decel_limit);
        desired_accel = dir * allowed_accel;
    }

    /* Rate-limit acceleration change by max_jerk * dt */
    float max_da = max_jerk * dt;
    float da = ClampFloat(desired_accel - st->accel, -max_da, max_da);
    st->accel = ClampFloat(st->accel + da, -max_accel, max_accel);

    /* Integrate acceleration into velocity */
    float next_vel = st->vel + st->accel * dt;

    /* Snap cleanly if we crossed target_vel and always zero carried accel to avoid overshoot/ringing */
    if ((vel_err > 0.0f && next_vel >= target_vel) ||
        (vel_err < 0.0f && next_vel <= target_vel)) {
        next_vel = target_vel;
        st->accel = 0.0f;
    }

    st->vel = next_vel;
    return st->vel;
}

float LowPass1P(float prev, float sample, float alpha)
{
    if (alpha <= 0.0f) return prev;
    if (alpha >= 1.0f) return sample;
    return prev + alpha * (sample - prev);
}
