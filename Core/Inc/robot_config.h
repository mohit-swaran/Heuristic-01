/**
  ******************************************************************************
  * @file           : robot_config.h
  * @brief          : Shared robot configuration constants, macros, and data
  *                   structures for Heuristic-01.
  ******************************************************************************
  */

#ifndef INC_ROBOT_CONFIG_H_
#define INC_ROBOT_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stdio.h"
#include "math.h"
#include "limits.h"
#include "string.h"
#include "stdbool.h"

/* Sensor I2C Addresses & Registers ------------------------------------------*/
#define VL53L0X_I2C_ADDR    (0x29 << 1) // 0x52 in 8-bit format

#define SENSOR_1_ADDR (0x30 << 1) // 0x60
#define SENSOR_2_ADDR (0x31 << 1) // 0x62
#define SENSOR_3_ADDR (0x32 << 1) // 0x64

/* Registers */
#define REG_I2C_SLAVE_ADDR      0x8A
#define REG_SYSRANGE_START      0x00
#define REG_RESULT_RANGE_RAW    0x14
#define VL53L0X_REG_RESULT_RANGE_STATUS 0x14

/* Motor & Kinematics Constants ----------------------------------------------*/
#define MAX_PWM     4799.0f
#define MIN_PWM     0.0f
#define BASE_SPEED  0.1f  // Default forward PWM speed (0 - 4799)

#define DEG_TO_RAD(deg) ((deg) * (M_PI / 180.0f))
#define CHASSIS_LENGTH 		  0.10f
#define WHEEL_RADIUS_M 		  (WHEEL_DIAMETER_M / 2)
#define WHEEL_DIAMETER_M      0.034f      // 34 mm wheel diameter
#define ENCODER_TICKS_PER_REV 750.0f // 410.f     // Ticks per wheel revolution
#define METERS_TO_TICKS(v_ms) \
    ((int16_t)(((v_ms) / (M_PI * WHEEL_DIAMETER_M)) * ENCODER_TICKS_PER_REV))
#define TICKS_TO_METER

/* DWT Cycle Counter Registers -----------------------------------------------*/
#define CoreDebug_DEMCR (*(volatile uint32_t*) 0xE000EDFC)
#define DWT_CTRL        (*(volatile uint32_t*) 0xE0001000)
#define DWT_CYCCNT      (*(volatile uint32_t*) 0xE0001004)

/* Navigation Parameters -----------------------------------------------------*/
#define TARGET_WALL_DIST_MM        100.0f
#define TARGET_HEADING_RAD         0.0f

/* Wall presence threshold. Should be clearly larger than
 * TARGET_WALL_DIST_MM (100mm) so the robot recognizes a wall with
 * room to react smoothly, but not so large it reacts to walls across
 * open areas / junctions. Start around 1.5-2x target distance. */
#define WALL_THRESHOLD_MM          130.0f
#define WALL_HYSTERESIS_MM         20.0f   /* gap between enter/exit thresholds */

#define FRONT_OBSTACLE_THRESHOLD_MM 100.0f
#define FRONT_BLOCK_DEBOUNCE_COUNT  3      /* consecutive close reads before reacting */

#define Y_ERR_FILTER_ALPHA          0.4f   /* lower = smoother, more lag */

#define MAX_OMEGA                  1.0f    /* rad/s, absolute saturation */
#define MAX_OMEGA_STEP              0.1f   /* rad/s change allowed per 40ms tick */

#define TURN_OMEGA                  2.0f   /* rad/s used while resolving a front block */

/* Exported Types ------------------------------------------------------------*/
typedef void (*pFunction)(void);

typedef struct {
    float Kp;           // Proportional gain
    float Ki;           // Integral gain
    float Kd;           // Derivative gain

    float integral;     // Accumulated error
    float prev_error;   // Previous error for derivative
    float max_integral; // Anti-windup limit
    float max_output;   // Max steering adjustment limit
} PID_Controller_t;

typedef struct {
    uint8_t addr;
    GPIO_TypeDef* xshut_port;
    uint16_t xshut_pin;
    uint16_t distance_mm;
} VL53L0X_Dev;

typedef struct {
	int x_front;
	int y_right;
	int y_left;
} tof_pack_t;

typedef struct {
	float acc[3];
	float gyro[3];
	float mag[3];
	float heading;
} imu_pack_t;

typedef struct {
    float x;
    float y;
    float theta;
    float v;
    float omega;
} robot_pose_t;

typedef struct {
    tof_pack_t tof;
    imu_pack_t imu;
    robot_pose_t pose;
    float y_err;
    float theta_err;
    float v_cmd;
    float omega_cmd;
    int16_t encA;
    int16_t encB;
} telemetry_pack_t;

typedef struct {
    int16_t deltaA;
    int16_t deltaB;
    int16_t current_cntA; // Add this
    int16_t current_cntB; // Add this
} EncoderDeltas_t;

/* ---- Nav state machine ------------------------------------------ */
typedef enum {
    NAV_FOLLOWING = 0,
    NAV_BLOCKED_TURNING
} nav_state_t;

/* External Hardware Handles (defined in main.c) -----------------------------*/
extern I2C_HandleTypeDef  hi2c1;
extern SPI_HandleTypeDef  hspi1;
extern TIM_HandleTypeDef  htim2;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim5;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef  hdma_usart1_tx;
extern DMA_HandleTypeDef  hdma_usart1_rx;

#ifdef __cplusplus
}
#endif

#endif /* INC_ROBOT_CONFIG_H_ */

