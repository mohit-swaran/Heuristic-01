/*
 * VL53L0X.c
 *
 *  Created on: Aug 26, 2026
 *      Author: mohit
 *
 *  Complete compact bare-metal ST/Pololu-equivalent VL53L0X driver:
 *  - MODEL_ID verification, 2.8V I/O DataInit, NVM Ref SPAD map, ST default tuning
 *  - One-time startup VHV + PhaseCal, then SYSTEM_SEQUENCE_CONFIG = 0xE8 (VHV/PHASECAL OFF)
 *  - Proper stop_variable write-back before continuous back-to-back ranging
 *  - 12-byte RESULT_RANGE_STATUS burst decoding (RangeStatus, SignalRate Q9.7, Range mm)
 *  - I2C1 PB8/PB9 9-clock bus recovery
 */

#include "main.h"   // Must be first so hi2c1 and HAL drivers are declared
#include "VL53L0X.h"

extern I2C_HandleTypeDef hi2c1; // Bring in the I2C handle from main.c

/* ST default VL53L0X tuning table (80 reg/val pairs) | W: const | R: VL53L0X_Begin */
static const uint8_t vl53l0x_default_tuning[][2] = {
    {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00},
    {0x10, 0x00}, {0x11, 0x00}, {0x24, 0x01}, {0x25, 0xFF},
    {0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
    {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00},
    {0x31, 0x04}, {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25},
    {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
    {0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00},
    {0x62, 0x00}, {0x64, 0x00}, {0x65, 0x00}, {0x66, 0xA0},
    {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
    {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00},
    {0x78, 0x21}, {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00},
    {0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
    {0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00},
    {0x34, 0x03}, {0x35, 0x44}, {0xFF, 0x01}, {0x31, 0x04},
    {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
    {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28},
    {0x67, 0x00}, {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE},
    {0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
    {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01},
    {0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00}
};

HAL_StatusTypeDef VL53L0X_WrByte(uint16_t DevAddr, uint8_t RegAddr, uint8_t Value)
{
    return HAL_I2C_Mem_Write(&hi2c1, DevAddr, RegAddr, I2C_MEMADD_SIZE_8BIT, &Value, 1, VL53L0X_TIMEOUT);
}

HAL_StatusTypeDef VL53L0X_RdByte(uint16_t DevAddr, uint8_t RegAddr, uint8_t *pData)
{
    return HAL_I2C_Mem_Read(&hi2c1, DevAddr, RegAddr, I2C_MEMADD_SIZE_8BIT, pData, 1, VL53L0X_TIMEOUT);
}

static HAL_StatusTypeDef VL53L0X_WrWord(uint16_t DevAddr, uint8_t RegAddr, uint16_t Value)
{
    uint8_t buf[2] = { (uint8_t)(Value >> 8), (uint8_t)(Value & 0xFFU) };
    return HAL_I2C_Mem_Write(&hi2c1, DevAddr, RegAddr, I2C_MEMADD_SIZE_8BIT, buf, 2, VL53L0X_TIMEOUT);
}

static HAL_StatusTypeDef VL53L0X_WrMulti(uint16_t DevAddr, uint8_t RegAddr, const uint8_t *pData, uint16_t Len)
{
    return HAL_I2C_Mem_Write(&hi2c1, DevAddr, RegAddr, I2C_MEMADD_SIZE_8BIT, (uint8_t *)pData, Len, VL53L0X_TIMEOUT);
}

static HAL_StatusTypeDef VL53L0X_RdMulti(uint16_t DevAddr, uint8_t RegAddr, uint8_t *pData, uint16_t Len)
{
    return HAL_I2C_Mem_Read(&hi2c1, DevAddr, RegAddr, I2C_MEMADD_SIZE_8BIT, pData, Len, VL53L0X_TIMEOUT);
}

static uint16_t VL53L0X_EncodeTimeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0;
    uint16_t ms_byte = 0;

    if (timeout_mclks == 0U) {
        return 0U;
    }

    ls_byte = timeout_mclks - 1U;
    while ((ls_byte & 0xFFFFFF00UL) > 0UL) {
        ls_byte >>= 1;
        ms_byte++;
    }
    return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFFU));
}

static HAL_StatusTypeDef VL53L0X_PerformSingleRefCal(uint8_t dev_addr, uint8_t vhv_init_byte)
{
    HAL_StatusTypeDef st = VL53L0X_WrByte(dev_addr, VL53L0X_REG_SYSRANGE_START, (uint8_t)(0x01U | vhv_init_byte));
    if (st != HAL_OK) {
        return st;
    }

    uint32_t start = HAL_GetTick();
    uint8_t irq = 0;
    while (1) {
        st = VL53L0X_RdByte(dev_addr, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &irq);
        if (st != HAL_OK) {
            return st;
        }
        if ((irq & 0x07U) != 0U) {
            break;
        }
        if ((HAL_GetTick() - start) > 200U) {
            return HAL_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    st = VL53L0X_WrByte(dev_addr, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (st != HAL_OK) {
        return st;
    }
    return VL53L0X_WrByte(dev_addr, VL53L0X_REG_SYSRANGE_START, 0x00);
}

static HAL_StatusTypeDef VL53L0X_GetSpadInfo(uint8_t dev_addr, uint8_t *count, bool *type_is_aperture)
{
    HAL_StatusTypeDef st;
    uint8_t tmp = 0;

    st  = VL53L0X_WrByte(dev_addr, 0x80, 0x01);
    st |= VL53L0X_WrByte(dev_addr, 0xFF, 0x01);
    st |= VL53L0X_WrByte(dev_addr, 0x00, 0x00);
    st |= VL53L0X_WrByte(dev_addr, 0xFF, 0x06);
    st |= VL53L0X_RdByte(dev_addr, 0x83, &tmp);
    st |= VL53L0X_WrByte(dev_addr, 0x83, (uint8_t)(tmp | 0x04U));
    st |= VL53L0X_WrByte(dev_addr, 0xFF, 0x07);
    st |= VL53L0X_WrByte(dev_addr, 0x81, 0x01);
    st |= VL53L0X_WrByte(dev_addr, 0x80, 0x01);
    st |= VL53L0X_WrByte(dev_addr, 0x94, 0x6B);
    st |= VL53L0X_WrByte(dev_addr, 0x83, 0x00);
    if (st != HAL_OK) {
        return HAL_ERROR;
    }

    uint32_t start = HAL_GetTick();
    tmp = 0;
    while (tmp == 0U) {
        st = VL53L0X_RdByte(dev_addr, 0x83, &tmp);
        if (st != HAL_OK) {
            return st;
        }
        if ((HAL_GetTick() - start) > 50U) {
            return HAL_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    st  = VL53L0X_WrByte(dev_addr, 0x83, 0x01);
    st |= VL53L0X_RdByte(dev_addr, 0x92, &tmp);
    if (st != HAL_OK) {
        return HAL_ERROR;
    }

    *count = (uint8_t)(tmp & 0x7FU);
    *type_is_aperture = ((tmp >> 7) & 0x01U) != 0U;

    st  = VL53L0X_WrByte(dev_addr, 0x81, 0x00);
    st |= VL53L0X_WrByte(dev_addr, 0xFF, 0x06);
    st |= VL53L0X_RdByte(dev_addr, 0x83, &tmp);
    st |= VL53L0X_WrByte(dev_addr, 0x83, (uint8_t)(tmp & (uint8_t)~0x04U));
    st |= VL53L0X_WrByte(dev_addr, 0xFF, 0x01);
    st |= VL53L0X_WrByte(dev_addr, 0x00, 0x01);
    st |= VL53L0X_WrByte(dev_addr, 0xFF, 0x00);
    st |= VL53L0X_WrByte(dev_addr, 0x80, 0x00);

    return (st == HAL_OK) ? HAL_OK : HAL_ERROR;
}

void VL53L0X_I2C_BusRecover(void)
{
    if ((HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY) &&
        (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET)) {
        return;
    }

    HAL_I2C_DeInit(&hi2c1);

    /* I2C1 uses PB8 (SCL) and PB9 (SDA) per stm32f4xx_hal_msp.c */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    for (volatile uint32_t d = 0; d < 400U; d++) {}

    /* Clock 9 open-drain pulses on SCL (PB8) to release any slave holding SDA low */
    for (uint8_t i = 0; i < 9U; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        for (volatile uint32_t d = 0; d < 400U; d++) {}
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile uint32_t d = 0; d < 400U; d++) {}
    }

    /* Generate clean STOP condition: SCL low -> SDA low -> SCL high -> SDA high */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    for (volatile uint32_t d = 0; d < 400U; d++) {}
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (volatile uint32_t d = 0; d < 400U; d++) {}
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    for (volatile uint32_t d = 0; d < 400U; d++) {}
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (volatile uint32_t d = 0; d < 400U; d++) {}

    /* Re-init I2C1 (HAL_I2C_MspInit restores PB8/PB9 to AF4 open-drain) */
    HAL_I2C_Init(&hi2c1);
}

static uint32_t VL53L0X_DecodeTimeout(uint16_t reg_val)
{
    return (((uint32_t)(reg_val & 0x00FFU)) << (uint32_t)((reg_val & 0xFF00U) >> 8)) + 1UL;
}

static uint32_t VL53L0X_MacroPeriodNs(uint32_t vcsel_period_pclks)
{
    return (((2304UL * vcsel_period_pclks * 1655UL) + 500UL) / 1000UL);
}

static HAL_StatusTypeDef VL53L0X_RdWord(uint16_t DevAddr, uint8_t RegAddr, uint16_t *pValue)
{
    uint8_t buf[2] = {0};
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, DevAddr, RegAddr, I2C_MEMADD_SIZE_8BIT, buf, 2, VL53L0X_TIMEOUT);
    if ((st == HAL_OK) && (pValue != NULL)) {
        *pValue = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    }
    return st;
}

static HAL_StatusTypeDef VL53L0X_SetBareMetalTimingBudget(uint8_t dev_addr, uint32_t budget_us)
{
    if (budget_us < 20000UL) {
        budget_us = 20000UL;
    }

    uint8_t pre_vcsel_reg = 0x06, final_vcsel_reg = 0x04, msrc_reg = 0x25;
    uint16_t pre_timeout_reg = 0x0096U;
    HAL_StatusTypeDef st;
    st  = VL53L0X_RdByte(dev_addr, 0x50, &pre_vcsel_reg);
    st |= VL53L0X_RdWord(dev_addr, 0x51, &pre_timeout_reg);
    st |= VL53L0X_RdByte(dev_addr, 0x46, &msrc_reg);
    st |= VL53L0X_RdByte(dev_addr, 0x70, &final_vcsel_reg);
    if (st != HAL_OK) {
        return HAL_ERROR;
    }

    uint32_t pre_vcsel_pclks   = ((uint32_t)pre_vcsel_reg + 1UL) * 2UL;
    uint32_t final_vcsel_pclks = ((uint32_t)final_vcsel_reg + 1UL) * 2UL;
    uint32_t pre_macro_ns      = VL53L0X_MacroPeriodNs(pre_vcsel_pclks);
    uint32_t final_macro_ns    = VL53L0X_MacroPeriodNs(final_vcsel_pclks);

    uint32_t pre_mclks  = VL53L0X_DecodeTimeout(pre_timeout_reg);
    uint32_t msrc_mclks = (uint32_t)msrc_reg + 1UL;
    uint32_t msrc_us    = ((msrc_mclks * pre_macro_ns) + 500UL) / 1000UL;
    uint32_t pre_us     = ((pre_mclks  * pre_macro_ns) + 500UL) / 1000UL;

    /* Exact ST/Pololu overhead for SYSTEM_SEQUENCE_CONFIG = 0xE8 (DSS + PRE_RANGE + FINAL_RANGE) */
    uint32_t used_us = 1320UL + 960UL + (2UL * (msrc_us + 690UL)) + (pre_us + 665UL) + 550UL;
    uint32_t final_range_us = (budget_us > used_us + 2000UL) ? (budget_us - used_us) : 2000UL;
    uint32_t final_range_mclks = (((final_range_us * 1000UL) + (final_macro_ns / 2UL)) / final_macro_ns);

    /* VL53L0X hardware requires pre_range_mclks added into FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI (0x71..0x72) */
    uint16_t encoded = VL53L0X_EncodeTimeout(final_range_mclks + pre_mclks);
    return VL53L0X_WrWord(dev_addr, 0x71, encoded);
}

HAL_StatusTypeDef VL53L0X_Begin(VL53L0X_Dev_t *dev)
{
    if (dev == NULL) {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef st;
    uint8_t reg = 0;

    /* 1. Verify MODEL_ID (0xC0 == 0xEE) */
    st = VL53L0X_RdByte(dev->addr, VL53L0X_REG_IDENTIFICATION_MODEL_ID, &reg);
    if ((st != HAL_OK) || (reg != 0xEEU)) {
        return HAL_ERROR;
    }

    /* 2. DataInit: 2.8V I/O mode, standard I2C mode, capture stop_variable, MSRC/pre-range limits, 0.25 MCPS */
    st  = VL53L0X_RdByte(dev->addr, 0x89, &reg);
    st |= VL53L0X_WrByte(dev->addr, 0x89, (uint8_t)(reg | 0x01U));
    st |= VL53L0X_WrByte(dev->addr, 0x88, 0x00);

    st |= VL53L0X_WrByte(dev->addr, 0x80, 0x01);
    st |= VL53L0X_WrByte(dev->addr, 0xFF, 0x01);
    st |= VL53L0X_WrByte(dev->addr, 0x00, 0x00);
    st |= VL53L0X_RdByte(dev->addr, 0x91, &dev->stop_variable);
    st |= VL53L0X_WrByte(dev->addr, 0x00, 0x01);
    st |= VL53L0X_WrByte(dev->addr, 0xFF, 0x00);
    st |= VL53L0X_WrByte(dev->addr, 0x80, 0x00);

    st |= VL53L0X_RdByte(dev->addr, 0x60, &reg);
    st |= VL53L0X_WrByte(dev->addr, 0x60, (uint8_t)(reg | 0x12U));
    st |= VL53L0X_WrWord(dev->addr, 0x44, 0x0020U); /* 0.25 MCPS (Q9.7) */
    st |= VL53L0X_WrByte(dev->addr, 0x01, 0xFF);
    if (st != HAL_OK) {
        return HAL_ERROR;
    }

    /* 3. StaticInit: NVM Reference SPAD calibration map */
    uint8_t spad_count = 0;
    bool spad_is_aperture = false;
    st = VL53L0X_GetSpadInfo(dev->addr, &spad_count, &spad_is_aperture);
    if (st != HAL_OK) {
        return st;
    }

    uint8_t ref_spad_map[6] = {0};
    st = VL53L0X_RdMulti(dev->addr, 0xB0, ref_spad_map, 6);
    if (st != HAL_OK) {
        return st;
    }

    st  = VL53L0X_WrByte(dev->addr, 0xFF, 0x01);
    st |= VL53L0X_WrByte(dev->addr, 0x4F, 0x00);
    st |= VL53L0X_WrByte(dev->addr, 0x4E, 0x2C);
    st |= VL53L0X_WrByte(dev->addr, 0xFF, 0x00);
    st |= VL53L0X_WrByte(dev->addr, 0xB6, 0xB4);
    if (st != HAL_OK) {
        return HAL_ERROR;
    }

    uint8_t first_spad = spad_is_aperture ? 12U : 0U;
    uint8_t spads_enabled = 0U;
    for (uint8_t i = 0; i < 48U; i++) {
        uint8_t byte_idx = (uint8_t)(i / 8U);
        uint8_t bit_mask = (uint8_t)(1U << (i % 8U));
        if ((i < first_spad) || (spads_enabled == spad_count)) {
            ref_spad_map[byte_idx] &= (uint8_t)~bit_mask;
        } else if ((ref_spad_map[byte_idx] & bit_mask) != 0U) {
            spads_enabled++;
        }
    }

    st = VL53L0X_WrMulti(dev->addr, 0xB0, ref_spad_map, 6);
    if (st != HAL_OK) {
        return st;
    }

    /* 4. StaticInit: Load ST default tuning settings (~80 registers) */
    const uint32_t tuning_len = (uint32_t)(sizeof(vl53l0x_default_tuning) / sizeof(vl53l0x_default_tuning[0]));
    for (uint32_t i = 0; i < tuning_len; i++) {
        st = VL53L0X_WrByte(dev->addr, vl53l0x_default_tuning[i][0], vl53l0x_default_tuning[i][1]);
        if (st != HAL_OK) {
            return st;
        }
    }

    /* 5. GPIO interrupt config (new sample ready, active-low, clear pending) */
    st  = VL53L0X_WrByte(dev->addr, 0x0A, 0x04);
    st |= VL53L0X_RdByte(dev->addr, 0x84, &reg);
    st |= VL53L0X_WrByte(dev->addr, 0x84, (uint8_t)(reg & (uint8_t)~0x10U));
    st |= VL53L0X_WrByte(dev->addr, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (st != HAL_OK) {
        return HAL_ERROR;
    }

    /* 6. Set SYSTEM_SEQUENCE_CONFIG = 0xE8 (DSS + PRE_RANGE + FINAL_RANGE; VHV & PHASECAL OFF!) + 20 ms (50 Hz) budget */
    st = VL53L0X_WrByte(dev->addr, 0x01, 0xE8);
    if (st != HAL_OK) {
        return st;
    }
    st = VL53L0X_SetBareMetalTimingBudget(dev->addr, 20000UL);
    if (st != HAL_OK) {
        return st;
    }

    /* 7. One-time startup RefCal (VHV then PhaseCal), then restore 0x01 = 0xE8 */
    st = VL53L0X_WrByte(dev->addr, 0x01, 0x01);
    if (st != HAL_OK) {
        return st;
    }
    st = VL53L0X_PerformSingleRefCal(dev->addr, 0x40);
    if (st != HAL_OK) {
        return st;
    }

    st = VL53L0X_WrByte(dev->addr, 0x01, 0x02);
    if (st != HAL_OK) {
        return st;
    }
    st = VL53L0X_PerformSingleRefCal(dev->addr, 0x00);
    if (st != HAL_OK) {
        return st;
    }

    /* Restore ranging sequence config with VHV and PHASECAL permanently disabled during ranging */
    st = VL53L0X_WrByte(dev->addr, 0x01, 0xE8);
    if (st != HAL_OK) {
        return st;
    }

    /* 8. StartContinuous: write dev->stop_variable back before SYSRANGE_START = 0x02 (BACKTOBACK) */
    st  = VL53L0X_WrByte(dev->addr, 0x80, 0x01);
    st |= VL53L0X_WrByte(dev->addr, 0xFF, 0x01);
    st |= VL53L0X_WrByte(dev->addr, 0x00, 0x00);
    st |= VL53L0X_WrByte(dev->addr, 0x91, dev->stop_variable);
    st |= VL53L0X_WrByte(dev->addr, 0x00, 0x01);
    st |= VL53L0X_WrByte(dev->addr, 0xFF, 0x00);
    st |= VL53L0X_WrByte(dev->addr, 0x80, 0x00);
    st |= VL53L0X_WrByte(dev->addr, VL53L0X_REG_SYSRANGE_START, VL53L0X_REG_SYSRANGE_MODE_BACKTOBACK);

    return (st == HAL_OK) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef VL53L0X_ReadRangeStatusPolled(uint8_t dev_addr,
                                                uint16_t *range_mm,
                                                uint8_t *range_status,
                                                uint16_t *signal_mcps_raw,
                                                uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    uint8_t irq_status = 0;

    while (1) {
        HAL_StatusTypeDef st = VL53L0X_RdByte(dev_addr, VL53L0X_REG_RESULT_INTERRUPT_STATUS, &irq_status);
        if (st != HAL_OK) {
            return st; /* Propagate real I2C HAL_ERROR / HAL_BUSY immediately */
        }
        if ((irq_status & 0x07U) != 0U) {
            break;
        }
        if ((HAL_GetTick() - start) > timeout_ms) {
            return HAL_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    /* 12-byte burst from 0x14 (RESULT_RANGE_STATUS):
     *   buf[0]     (0x14): RangeStatus = (buf[0] & 0x78) >> 3  (11 = valid)
     *   buf[6..7]  (0x1A..0x1B): SignalRateRtnMegaCps (Q9.7 MCPS)
     *   buf[10..11](0x1E..0x1F): Range (mm) */
    uint8_t buf[12];
    HAL_StatusTypeDef st = VL53L0X_RdMulti(dev_addr, VL53L0X_REG_RESULT_RANGE_STATUS, buf, 12);
    if (st != HAL_OK) {
        return st;
    }

    if (range_status != NULL) {
        *range_status = (uint8_t)((buf[0] & 0x78U) >> 3);
    }
    if (signal_mcps_raw != NULL) {
        *signal_mcps_raw = (uint16_t)(((uint16_t)buf[6] << 8) | buf[7]);
    }
    if (range_mm != NULL) {
        *range_mm = (uint16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    }

    return VL53L0X_WrByte(dev_addr, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}
