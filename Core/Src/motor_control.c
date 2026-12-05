/**
  ******************************************************************************
  * @file           : motor_control.c
  * @brief          : Motor PWM Drivers, Encoder Delta Reader, PID Controllers,
  *                   Inverse Kinematics, and Odometry Integration.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "motor_control.h"

/* PID Controllers & Robot Pose ----------------------------------------------*/
PID_Controller_t speed_pid_A = {
    .Kp = 3.5f,
    .Ki = 2.25f,
    .Kd = 0.01f,

    .integral = 0.0f,
    .prev_error = 0.0f,
    .max_integral = 3500.0f,
    .max_output = 4799.0f
};

PID_Controller_t speed_pid_B = {
    .Kp = 3.5f,
    .Ki = 2.25f,
    .Kd = 0.01f,

    .integral = 0.0f,
    .prev_error = 0.0f,
    .max_integral = 3500.0f,
    .max_output = 4799.0f
};

// WALL FOLLOWING PID CONTROLLER
PID_Controller_t wall_pid = {
    .Kp = 0.05f,    // Proportional: How aggressively to turn towards the center
    .Ki = 0.0001f,  // Integral: Closes steady-state gaps
    .Kd = 0.01f,    // Derivative: Dampens oscillations (acts like heading correction)

    .integral = 0.0f,
    .prev_error = 0.0f,
    .max_integral = 2.0f,
    .max_output = 2.0f // Max turn rate in rad/s
};

PID_Controller_t heading_pid = {
    .Kp = 0.1f,          /* Start small and tune up */
    .Ki = 0.02f,          /* Keep 0 while tuning straight-line P/D */
    .Kd = 0.015f,         /* Light damping if needed */
    .integral = 0.0f,
    .prev_error = 0.0f,
    .max_integral = 0.15f,
    .max_output = 0.3f  /* Max speed trim (m/s) added/subtracted from base_vel */
};

robot_pose_t robot_pose = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

int m = 0; //Moto State
volatile bool motors_armed = true;

volatile int16_t latest_cntA = 0;
volatile int16_t latest_cntB = 0;

volatile bool joystick_mode = false;
volatile bool testmode = false;
/* GLOBAL STARTUP GATE FLAG */
volatile uint8_t reset_odom_flag = 0;
volatile uint8_t system_started = 0;
volatile bool is_robot_flipped = false;
volatile float user_target_speed_ms = 0.0f;
/* Functions -----------------------------------------------------------------*/

EncoderDeltas_t Read_Encoder_Deltas(void) {
    static uint16_t prev_cntA = 0;
    static uint16_t prev_cntB = 0;

    // Read counter as uint16_t matching timer register
    uint16_t current_cntA = (uint16_t)__HAL_TIM_GET_COUNTER(&htim5);
    uint16_t current_cntB = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

    EncoderDeltas_t deltas;
    // Unsigned subtraction correctly handles overflow across 0/65535 bounds
    deltas.deltaA = (int16_t)(prev_cntA - current_cntA);
    deltas.deltaB = (int16_t)(prev_cntB - current_cntB);
    deltas.current_cntA = current_cntA;
    deltas.current_cntB = current_cntB;

    prev_cntA = current_cntA;
    prev_cntB = current_cntB;

    return deltas;
}

float Compute_PID(PID_Controller_t *pid, float error, float dt)
{
    float p_term = pid->Kp * error;

    pid->integral += error * dt;
    if (pid->integral > pid->max_integral)  pid->integral = pid->max_integral;
    if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;
    float i_term = pid->Ki * pid->integral;

    float derivative = (error - pid->prev_error) / dt;
    float d_term = pid->Kd * derivative;

    pid->prev_error = error;

    float output = p_term + i_term + d_term;

    if (output > pid->max_output)  output = pid->max_output;
    if (output < -pid->max_output) output = -pid->max_output;

    return output;
}

float normalize_angle(float angle) {
    while (angle > M_PI)  angle -= 2.0f * M_PI;
    while (angle < -M_PI) angle += 2.0f * M_PI;
    return angle;
}

void UpdateOdometry(int16_t ticksA, int16_t ticksB, float dt) {
    if (dt <= 0.0f) return;

    // Convert wheel tick deltas into linear distance traveled (meters)
    float ds_R = ((float)ticksA / ENCODER_TICKS_PER_REV) * (M_PI * WHEEL_DIAMETER_M);
    float ds_L = ((float)ticksB / ENCODER_TICKS_PER_REV) * (M_PI * WHEEL_DIAMETER_M);

    // Linear translation (ds) and angular rotation (dtheta) deltas
    float ds = (ds_R + ds_L) / 2.0f;
    float dtheta = (ds_R - ds_L) / CHASSIS_LENGTH; // Fixed parenthesis grouping

    // Mid-step orientation for arc-integration
    float mid_theta = robot_pose.theta + (dtheta / 2.0f);

    // Integrate position across global frame
    robot_pose.x += ds * cosf(mid_theta); // Fixed: accumulate with +=
    robot_pose.y += ds * sinf(mid_theta); // Fixed: accumulate with +=
    robot_pose.theta = normalize_angle(robot_pose.theta + dtheta);

    // Instantaneous body velocities
    robot_pose.v = ds / dt;
    robot_pose.omega = dtheta / dt;
}

void compute_wall_pid_velocity(float y_err, float dt, float *v_cmd, float *ang_cmd) {
    // 1. SET BASE VELOCITY
    float v_max = 0.5f;

    // 2. APPLY PID CONTROL LAW
    // Calculate steering correction using the PID controller on the lateral error
    float steering_correction = Compute_PID(&wall_pid, y_err, dt);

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

void CalcIK(float v, float ang_v, float *ang_R, float *ang_L){

	*ang_R = (v + (ang_v * CHASSIS_LENGTH / 2.0)) ;
	*ang_L = (v - (ang_v * CHASSIS_LENGTH / 2.0));
}



static uint32_t MapMagnitudeToPwm(int16_t abs_cmd, float cmd_max, float pwm_min, float pwm_max)
{
    if (abs_cmd <= 0 || cmd_max <= 0.0f) {
        return 0U;
    }

    float norm = (float)abs_cmd / cmd_max;
    if (norm > 1.0f) {
        norm = 1.0f;
    }

    float mapped = pwm_min + norm * (pwm_max - pwm_min);
    if (mapped < 0.0f) {
        mapped = 0.0f;
    }
    if (mapped > 4799.0f) {
        mapped = 4799.0f;
    }

    return (uint32_t)mapped;
}

void Move_MotorA(int16_t magn)
{
    uint32_t pwm_value = 0U;

    if (magn > 0) {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
        pwm_value = MapMagnitudeToPwm(magn, MAGN_FULL_SCALE, CAL_MIN_FWD_A, CAL_MAX_FWD_A);
    } else if (magn < 0) {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
        pwm_value = MapMagnitudeToPwm((int16_t)(-(int32_t)magn), MAGN_FULL_SCALE, CAL_MIN_REV_A, CAL_MAX_REV_A);
    } else {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
        pwm_value = 0U;
    }

    if (pwm_value > 4799U) {
        pwm_value = 4799U;
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm_value);
}

void Move_MotorB(int16_t magn) {
    uint32_t pwm_value = 0;
    if (magn > 0) {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
        pwm_value = MapMagnitudeToPwm(magn, MAGN_FULL_SCALE, CAL_MIN_FWD_B, CAL_MAX_FWD_B);
    } else if (magn < 0) {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
        pwm_value = MapMagnitudeToPwm((int16_t)(-(int32_t)magn), MAGN_FULL_SCALE, CAL_MIN_REV_B, CAL_MAX_REV_B);
    } else {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
        pwm_value = 0U;
    }
    if (pwm_value > 4799U) {
            pwm_value = 4799U;
        }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm_value);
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

    /* Snap cleanly if we crossed or are very close to target_vel with near-zero accel */
    if ((vel_err > 0.0f && next_vel >= target_vel) ||
        (vel_err < 0.0f && next_vel <= target_vel)) {
        next_vel = target_vel;
        if (fabsf(desired_accel) < 1e-3f) {
            st->accel = 0.0f;
        }
    }

    st->vel = next_vel;
    return st->vel;
}

float FilterWheelSpeed(float prev, float sample, float alpha)
{
    return prev + alpha * (sample - prev);
}
