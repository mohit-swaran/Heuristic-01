/*
 * VL53L0X.h
 *
 *  Created on: Aug 26, 2026
 *      Author: mohit
 */

#ifndef INC_VL53L0X_H_
#define INC_VL53L0X_H_

#include <stdint.h>
#include "main.h" // Needed for GPIO_TypeDef and HAL types
#include "FreeRTOS.h"
#include "task.h"      // <-- add: for vTaskDelay / pdMS_TO_TICKS
#include <stdbool.h>   // for bool/true/false

// Result & control registers
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS   0x13
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR    0x0B
#define VL53L0X_REG_RESULT_RANGE_STATUS       0x14
#define VL53L0X_REG_SYSRANGE_START            0x00
#define VL53L0X_REG_SYSRANGE_MODE_BACKTOBACK  0x02
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID   0xC0
#define VL53L0X_TIMEOUT                       20

typedef struct {
    uint8_t addr;              // Unique 8-bit I2C address (e.g., 0x60)
    GPIO_TypeDef* xshut_port;  // GPIO Port for XSHUT pin
    uint16_t xshut_pin;        // GPIO Pin for XSHUT
    uint8_t stop_variable;     // Each sensor stores its own StopVariable
    uint16_t distance_mm;      // Latest ranging result
} VL53L0X_Dev_t;

HAL_StatusTypeDef VL53L0X_WrByte(uint16_t DevAddr, uint8_t RegAddr, uint8_t Value);
HAL_StatusTypeDef VL53L0X_RdByte(uint16_t DevAddr, uint8_t RegAddr, uint8_t *pData);
HAL_StatusTypeDef VL53L0X_Begin(VL53L0X_Dev_t *dev);
HAL_StatusTypeDef VL53L0X_ReadRangeStatusPolled(uint8_t dev_addr,
                                                uint16_t *range_mm,
                                                uint8_t *range_status,
                                                uint16_t *signal_mcps_raw,
                                                uint32_t timeout_ms);
void VL53L0X_I2C_BusRecover(void);

#endif /* INC_VL53L0X_H_ */
