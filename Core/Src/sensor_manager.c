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

/* --- VL53L0X ToF Sensor Descriptors --- */
VL53L0X_Dev_t sensor1 = { .addr = SENSOR_1_ADDR, .xshut_port = TOF1XSHUT_GPIO_Port, .xshut_pin = TOF1XSHUT_Pin, .stop_variable = 0 }; /* Right ToF (0x60) | W: VL53L0X_Init_All, Reset_Locked_Sensor | R: tof_task */
VL53L0X_Dev_t sensor2 = { .addr = SENSOR_2_ADDR, .xshut_port = TOF2XSHUT_GPIO_Port, .xshut_pin = TOF2XSHUT_Pin, .stop_variable = 0 }; /* Front ToF (0x62) | W: VL53L0X_Init_All, Reset_Locked_Sensor | R: tof_task */
VL53L0X_Dev_t sensor3 = { .addr = SENSOR_3_ADDR, .xshut_port = TOF3XSHUT_GPIO_Port, .xshut_pin = TOF3XSHUT_Pin, .stop_variable = 0 }; /* Left ToF  (0x64) | W: VL53L0X_Init_All, Reset_Locked_Sensor | R: tof_task */

/* --- Magnetometer Hard/Soft-Iron Calibration (MotionCal) --- */
const float offset_x = 69.81f; /* Hard-iron X offset [uT] | W: const | R: imu_task */
const float offset_y = 7.25f;  /* Hard-iron Y offset [uT] | W: const | R: imu_task */
const float offset_z = 19.52f; /* Hard-iron Z offset [uT] | W: const | R: imu_task */

/* Soft-iron 3x3 matrix [unitless] | W: const | R: imu_task */
const float soft_iron[3][3] = {
    {  1.014f,  0.024f,  0.013f },
    {  0.024f,  0.985f, -0.008f },
    {  0.013f, -0.008f,  1.002f }
};

/* --------------------------------------------------------------------------
 * ISM330DHCX SPI bus wrappers (CS = PA4)
 * -------------------------------------------------------------------------- */
int32_t BSP_SPI1_WriteReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len) {
    (void)Addr;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    BSP_SPI1_Send((uint8_t*)&Reg, 1);
    int32_t ret = BSP_SPI1_Send(pData, Len);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return ret;
}

int32_t BSP_SPI1_ReadReg(uint16_t Addr, uint16_t Reg, uint8_t *pData, uint16_t Len) {
    (void)Addr;
    uint8_t reg_addr = (uint8_t)Reg | 0x80;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    BSP_SPI1_Send(&reg_addr, 1);
    int32_t ret = BSP_SPI1_Recv(pData, Len);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return ret;
}

static HAL_StatusTypeDef VL53L0X_BringUpOne(VL53L0X_Dev_t *dev, const char *name) {
    HAL_GPIO_WritePin(dev->xshut_port, dev->xshut_pin, GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS(10));

    HAL_StatusTypeDef st = VL53L0X_WrByte(VL53L0X_I2C_ADDR, REG_I2C_SLAVE_ADDR, dev->addr >> 1);
    if (st != HAL_OK) {
        /* Fallback: check if sensor is already responding at its assigned address */
        uint8_t id = 0;
        st = VL53L0X_RdByte(dev->addr, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &id);
        if ((st != HAL_OK) || (id != 0xEEU)) {
            printf("ToF %s (0x%02X): ADDR FAIL (st=%d)\r\n", name, dev->addr, (int)st);
            return HAL_ERROR;
        }
    }

    st = VL53L0X_Begin(dev);
    printf("ToF %s (0x%02X): %s\r\n", name, dev->addr, (st == HAL_OK) ? "OK" : "BEGIN FAIL");
    return st;
}

void VL53L0X_Init_All(void) {
    // 1. Force all into shutdown first so no locked sensor can clamp SDA during I2C recovery
    HAL_GPIO_WritePin(sensor1.xshut_port, sensor1.xshut_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(sensor2.xshut_port, sensor2.xshut_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(sensor3.xshut_port, sensor3.xshut_pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(30));

    // 2. Recover I2C1 bus while all sensors are held in shutdown
    VL53L0X_I2C_BusRecover();

    // 3. Sequentially release XSHUT, assign unique I2C addresses, and run full ST init + RefCal
    VL53L0X_BringUpOne(&sensor1, "R/sen1");
    VL53L0X_BringUpOne(&sensor2, "F/sen2");
    VL53L0X_BringUpOne(&sensor3, "L/sen3");
}

// Helper function to auto-recover a locked VL53L0X sensor on the fly via XSHUT
void Reset_Locked_Sensor(VL53L0X_Dev_t *dev) {
    // 1. Force hardware shutdown first so a locked sensor releases SDA before bus recovery
    HAL_GPIO_WritePin(dev->xshut_port, dev->xshut_pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 2. Recover I2C1 bus while the locked sensor is held in shutdown
    VL53L0X_I2C_BusRecover();

    // 3. Re-enable XSHUT, remap address, and re-run full ST init + RefCal
    VL53L0X_BringUpOne(dev, "Reset");
}

