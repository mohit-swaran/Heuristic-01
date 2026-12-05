/**
  ******************************************************************************
  * @file           : sensor_manager.c
  * @brief          : ToF (VL53L0X), IMU (ISM330DHCX) and Magnetometer
  *                   (MMC5983MA) hardware wrappers and initialization.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "sensor_manager.h"
#include "FreeRTOS.h"
#include "task.h"

/* Sensor Instances & Calibration Constants ----------------------------------*/
VL53L0X_Dev_t sensor1 = { .addr = SENSOR_1_ADDR, .xshut_port = TOF1XSHUT_GPIO_Port, .xshut_pin = TOF1XSHUT_Pin, .stop_variable = 0,
	    .distance_mm = 0};
VL53L0X_Dev_t sensor2 = { .addr = SENSOR_2_ADDR, .xshut_port = TOF2XSHUT_GPIO_Port, .xshut_pin = TOF2XSHUT_Pin, .stop_variable = 0,
	    .distance_mm = 0};
VL53L0X_Dev_t sensor3 = { .addr = SENSOR_3_ADDR, .xshut_port = TOF3XSHUT_GPIO_Port, .xshut_pin = TOF3XSHUT_Pin, .stop_variable = 0,
	    .distance_mm = 0};

//Mag configs
MMC5983MA_t myMag;
ISM330DHCX_Object_t ism330dhcx_obj;

const float offset_x = -72.34f;
const float offset_y = 0.12f;
const float offset_z = -7.62f ;

const float soft_iron[3][3] = {
    {  1.003f,  0.017f, -0.000f },
    {  0.017f,  1.010f,  0.031f },
    { -0.000f,  0.031f,  0.989f }
};

double initial_wrld_heading = -1000.0;
double relative_heading = 0.0;
uint16_t distance;

/* --------------------------------------------------------------------------
 * ISM330DHCX SPI bus wrappers (CS = PA4)
 * -------------------------------------------------------------------------- */
int32_t BSP_SPI1_WriteReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    BSP_SPI1_Send((uint8_t*)&Reg, 1);
    int32_t ret = BSP_SPI1_Send(pData, Len);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return ret;
}

int32_t BSP_SPI1_ReadReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len) {
    uint8_t reg_addr = (uint8_t)Reg | 0x80;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    BSP_SPI1_Send(&reg_addr, 1);
    int32_t ret = BSP_SPI1_Recv(pData, Len);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return ret;
}

void VL53L0X_Init_All(void) {
    // 1. Force all into shutdown
    HAL_GPIO_WritePin(sensor1.xshut_port, sensor1.xshut_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(sensor2.xshut_port, sensor2.xshut_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(sensor3.xshut_port, sensor3.xshut_pin, GPIO_PIN_RESET);
    HAL_Delay(30);

    // --- Sensor 1 (Right) ---
    HAL_GPIO_WritePin(sensor1.xshut_port, sensor1.xshut_pin, GPIO_PIN_SET);
    HAL_Delay(10);
    VL53L0X_WrByte(VL53L0X_I2C_ADDR, REG_I2C_SLAVE_ADDR, sensor1.addr >> 1); // Remap address
    VL53L0X_SetBareMetalTimingBudget(sensor1.addr, 20000);// Initialize its object parameters
    VL53L0X_Begin(&sensor1);

    // --- Sensor 2 (Front) ---
    HAL_GPIO_WritePin(sensor2.xshut_port, sensor2.xshut_pin, GPIO_PIN_SET);
    HAL_Delay(10);
    VL53L0X_WrByte(VL53L0X_I2C_ADDR, REG_I2C_SLAVE_ADDR, sensor2.addr >> 1);
    VL53L0X_SetBareMetalTimingBudget(sensor2.addr, 20000);
    VL53L0X_Begin(&sensor2);

    // --- Sensor 3 (Left) ---
    HAL_GPIO_WritePin(sensor3.xshut_port, sensor3.xshut_pin, GPIO_PIN_SET);
    HAL_Delay(10);
    VL53L0X_WrByte(VL53L0X_I2C_ADDR, REG_I2C_SLAVE_ADDR, sensor3.addr >> 1);
    VL53L0X_SetBareMetalTimingBudget(sensor3.addr, 20000);
    VL53L0X_Begin(&sensor3);

    printf("All sensors initialized via object structs!\r\n");
}

// Helper function to auto-recover a locked VL53L0X sensor on the fly via XSHUT
void Reset_Locked_Sensor(VL53L0X_Dev_t *dev) {

//	printf("Resetting sens %d\n\r", dev->addr);
    // 1. Force hardware shutdown using the struct's port and pin
    HAL_GPIO_WritePin(dev->xshut_port, dev->xshut_pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 2. Bring sensor back up
    HAL_GPIO_WritePin(dev->xshut_port, dev->xshut_pin, GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 3. Reassign its I2C slave address
    VL53L0X_WrByte(VL53L0X_I2C_ADDR, REG_I2C_SLAVE_ADDR, dev->addr >> 1);

    // 4. Re-initialize using the proper pointer struct expected by VL53L0X_Begin

    VL53L0X_SetBareMetalTimingBudget(dev->addr, 20000);
    VL53L0X_Begin(dev);
}

