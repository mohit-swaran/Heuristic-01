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
extern VL53L0X_Dev_t       sensor1;
extern VL53L0X_Dev_t       sensor2;
extern VL53L0X_Dev_t       sensor3;
extern MMC5983MA_t         myMag;
extern ISM330DHCX_Object_t ism330dhcx_obj;

extern const float offset_x;
extern const float offset_y;
extern const float offset_z;
extern const float soft_iron[3][3];

extern double   initial_wrld_heading;
extern double   relative_heading;
extern uint16_t distance;

/* Exported Function Prototypes ----------------------------------------------*/
int32_t BSP_SPI1_WriteReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len);
int32_t BSP_SPI1_ReadReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len);
void VL53L0X_Init_All(void);
void Reset_Locked_Sensor(VL53L0X_Dev_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* INC_SENSOR_MANAGER_H_ */

