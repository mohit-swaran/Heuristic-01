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
#include "ota_receiver.h"

/* Exported Cross-File RTOS & Mode Globals -----------------------------------*/
extern QueueHandle_t xUartRxQueue;             /* USART1 RX command queue (5x32 B) | W: HAL_UART_RxCpltCallback (sys_comm.c) | R: main_task */
extern volatile bool heading_test_enabled;     /* Heading test task active | W: main_task (HT/J/T), ota_receiver.c | R: vHeadingTestTask, vLocalNavigationTask, vTelemetryTask, main_task */
extern volatile bool motioncal_stream_enabled; /* MotionCal raw stream active | W: main_task (MC), ota_receiver.c | R: vMotionCalTask, imu_task */
extern volatile bool telemetry_enabled;        /* Binary CRC-16 telemetry active | W: main_task (TEL), ota_receiver.c | R: vTelemetryTask */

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

