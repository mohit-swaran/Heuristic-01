/**
  ******************************************************************************
  * @file           : task_handler.h
  * @brief          : Header for task_handler.c - FreeRTOS Queues, Task Handles,
  *                   Task Initialization, and Application Tasks.
  ******************************************************************************
  */

#ifndef INC_TASK_HANDLER_H_
#define INC_TASK_HANDLER_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "robot_config.h"
#include "sensor_manager.h"
#include "motor_control.h"
#include "sys_comm.h"
#include "telemetry_proto.h"

/* Exported FreeRTOS Queues --------------------------------------------------*/
extern QueueHandle_t xTofQueue;
extern QueueHandle_t xUartRxQueue;
extern QueueHandle_t xImuQueue;
extern QueueHandle_t xTelemetryQueue;
extern QueueHandle_t xJoystickQueue;

/* Exported FreeRTOS Task Handles --------------------------------------------*/
extern TaskHandle_t tof_task_handler;
extern TaskHandle_t main_task_handler;
extern TaskHandle_t imu_task_handler;
extern TaskHandle_t motor_task_handler;
extern TaskHandle_t local_navigation_task_handler;
extern TaskHandle_t orientation_task_handler;
extern TaskHandle_t telemetry_task_handler;
extern TaskHandle_t joystick_task_handler;
extern TaskHandle_t heading_task_handler;
extern TaskHandle_t motioncal_task_handler;

/* Exported Function Prototypes ----------------------------------------------*/
BaseType_t TaskHandler_Init(void);

// FreeRTOS Tasks
void tof_task(void *parameters);
void main_task(void *parameters);
void imu_task(void *parameters);
void xOrientationCheckTask(void *parameters);
void vMotorController(void *parameters);
void vLocalNavigationTask(void *parameters);
void vTelemetryTask(void *parameters);
void vJoystickTask(void *parameters);
void vHeadingTestTask(void *parameters);
void vMotionCalTask(void *parameters);


void set_current_heading_rad(float heading_rad);
float get_current_heading_rad(void);
void set_target_heading_rad(float heading_rad);
float get_target_heading_rad(void);
void set_current_gyro_z_rads(float gyro_z_rads);
float get_current_gyro_z_rads(void);
void set_heading_deg(float new_deg);


#ifdef __cplusplus
}
#endif

#endif /* INC_TASK_HANDLER_H_ */

