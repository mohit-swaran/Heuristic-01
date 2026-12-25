/**
  ******************************************************************************
  * @file           : motor_control.h
  * @brief          : Header for motor_control.c - Motor PWM, Encoders, PID
  *                   Controllers, Kinematics, and Odometry.
  ******************************************************************************
  */

#ifndef INC_MOTOR_CONTROL_H_
#define INC_MOTOR_CONTROL_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "robot_config.h"


#define MAGN_FULL_SCALE     4799.0f   /* Match max |magn| passed into Move_MotorA */
#define CAL_MIN_FWD_A       741.0f    /* Calibrated forward start PWM on TIM3 (0..4799) */
#define CAL_MAX_FWD_A       4799.0f
#define CAL_MIN_REV_A       0.0f    /* Replace with your calibrated reverse start PWM */
#define CAL_MAX_REV_A       4799.0f
#define CAL_MIN_FWD_B       515.0f    /* Calibrated forward start PWM on TIM3 (0..4799) */
#define CAL_MAX_FWD_B       4799.0f
#define CAL_MIN_REV_B       0.0f    /* Replace with your calibrated reverse start PWM */
#define CAL_MAX_REV_B       4799.0f

#define MAX_ACCEL_MPS2      4.0f    /* Max acceleration / deceleration (m/s^2) */
#define MAX_JERK_MPS3       20.0f    /* Max jerk (m/s^3) for S-curve smoothing */
#define VEL_LPF_ALPHA       0.40f   /* Low-pass filter weight for measured wheel speed (0..1) */
#define STOP_SPEED_THRESH   0.03f   /* Speed threshold (m/s) to lock zero PWM when target is 0 */

/* Exported PID & Robot State Variables --------------------------------------*/
/* --- PID Controllers --- */
extern PID_Controller_t speed_pid_A; /* Right wheel velocity PID [PWM] | W: main_task, vMotorController | R: vMotorController */
extern PID_Controller_t speed_pid_B; /* Left wheel velocity PID [PWM] | W: main_task, vMotorController | R: vMotorController */
extern PID_Controller_t wall_pid;    /* Lateral wall-centering PID [rad/s] | W: main_task, compute_wall_pid_velocity | R: compute_wall_pid_velocity */
extern PID_Controller_t heading_pid; /* Outer IMU heading PID [m/s trim] | W: main_task, vHeadingTestTask | R: vHeadingTestTask */

/* --- Odometry, Safety & Mode Flags --- */
extern robot_pose_t     robot_pose;      /* Fused pose (x,y [m], theta [rad], wheel v [m/s], omega [rad/s]) | W: UpdateOdometry, Reset_Odometry | R: imu_task, vTelemetryTask */
extern volatile bool    motors_armed;    /* Master motor arm gate | W: main_task (M), xOrientationCheckTask, ota_receiver.c | R: vMotorController, vHeadingTestTask, vTelemetryTask, main_task */
extern volatile bool    joystick_mode;   /* Manual joystick override active | W: main_task (J/HT), ota_receiver.c | R: vJoystickTask, vLocalNavigationTask, vHeadingTestTask, vTelemetryTask, main_task */
extern volatile uint8_t reset_odom_flag; /* Pending odometry zero request | W: main_task (odr,1), Reset_Odometry | R: vMotorController */

typedef struct {
    float vel;
    float accel;
} scurve_vel_t;


/* Exported Function Prototypes ----------------------------------------------*/
EncoderDeltas_t Read_Encoder_Deltas(void);
void Reset_PID(PID_Controller_t *pid);
float Compute_PID(PID_Controller_t *pid, float error, float dt, const float *measured_rate);
float normalize_angle(float angle);
void UpdateOdometry(int16_t ticksA, int16_t ticksB, float dt,
                    float scaleA, float scaleB,
                    bool use_imu_heading, float imu_heading_rad);
void compute_wall_pid_velocity(float y_err, float dt, float *v_cmd, float *ang_cmd);
void Reset_Odometry(void);
void CalcIK(float v, float ang_v, float *ang_R, float *ang_L);
void Move_MotorA(int16_t magn);
void Move_MotorB(int16_t magn);
float LowPass1P(float prev, float sample, float alpha);
float StepSCurveVel(scurve_vel_t *st, float target_vel, float max_accel, float max_jerk, float dt);
float ClampFloat(float val, float min_val, float max_val);


#ifdef __cplusplus
}
#endif

#endif /* INC_MOTOR_CONTROL_H_ */

