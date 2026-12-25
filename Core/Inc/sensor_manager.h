/**
  ******************************************************************************
  * @file           : sensor_manager.h
  * @brief          : Header for sensor_manager.c - ToF (VL53L0X), IMU
  *                   (ISM330DHCX) and Magnetometer (MMC5983MA) interfaces.
  ******************************************************************************
  */

#ifndef INC_SENSOR_MANAGER_H_
#define INC_SENSOR_MANAGER_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "robot_config.h"
#include "MMC5983MA.h"
#include "ism330dhcx.h"
#include "custom_bus.h"
#include <VL53L0X.h>

/* Exported Variables --------------------------------------------------------*/
/* --- VL53L0X ToF Sensor Descriptors --- */
extern VL53L0X_Dev_t sensor1; /* Right ToF (0x60) | W: VL53L0X_Init_All, Reset_Locked_Sensor | R: tof_task */
extern VL53L0X_Dev_t sensor2; /* Front ToF (0x62) | W: VL53L0X_Init_All, Reset_Locked_Sensor | R: tof_task */
extern VL53L0X_Dev_t sensor3; /* Left ToF  (0x64) | W: VL53L0X_Init_All, Reset_Locked_Sensor | R: tof_task */

/* --- Magnetometer Calibration Constants (MotionCal) --- */
extern const float offset_x;        /* Hard-iron X offset [uT] | W: const | R: imu_task */
extern const float offset_y;        /* Hard-iron Y offset [uT] | W: const | R: imu_task */
extern const float offset_z;        /* Hard-iron Z offset [uT] | W: const | R: imu_task */
extern const float soft_iron[3][3]; /* Soft-iron 3x3 matrix [unitless] | W: const | R: imu_task */

/* Exported Function Prototypes ----------------------------------------------*/
int32_t BSP_SPI1_WriteReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len);
int32_t BSP_SPI1_ReadReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len);
void VL53L0X_Init_All(void);
void Reset_Locked_Sensor(VL53L0X_Dev_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* INC_SENSOR_MANAGER_H_ */

