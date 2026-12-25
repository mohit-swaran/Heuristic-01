/*
 * MMC5983MA.c
 * STM32 HAL + FreeRTOS Driver for MMC5983MA Magnetometer
 * Aligned with SparkFun_MMC5983MA_Arduino_Library & MMC5983MA Datasheet
 */

#include "MMC5983MA.h"
#include "MMC5983MA_CONST.h"
#include "FreeRTOS.h"
#include "task.h"

// --- Private Helper Prototypes ---
static bool MMC5983_SetShadowBit(MMC5983MA_t *dev, uint8_t registerAddress, uint8_t bitMask, bool doWrite);
static bool MMC5983_ClearShadowBit(MMC5983MA_t *dev, uint8_t registerAddress, uint8_t bitMask, bool doWrite);
static bool MMC5983_IsShadowBitSet(MMC5983MA_t *dev, uint8_t registerAddress, uint8_t bitMask);
static uint16_t MMC5983_GetTimeout(MMC5983MA_t *dev);

// --- Initialization ---

MMC5983MA_Status MMC5983_Init(MMC5983MA_t *dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin)
{
    dev->io.spiHandle = hspi;
    dev->io.csPort = csPort;
    dev->io.csPin = csPin;

    // Ensure CS starts deselected (HIGH)
    HAL_GPIO_WritePin(dev->io.csPort, dev->io.csPin, GPIO_PIN_SET);

    // Clear shadow registers (INT_CTRL_0..3 are write-only on MMC5983MA)
    dev->shadow.internalControl0 = 0;
    dev->shadow.internalControl1 = 0;
    dev->shadow.internalControl2 = 0;
    dev->shadow.internalControl3 = 0;

    if (!MMC5983_IsConnected(dev))
    {
        return MMC5983MA_ERROR_ID_MISMATCH;
    }

    return MMC5983MA_OK;
}

bool MMC5983_IsConnected(MMC5983MA_t *dev)
{
    uint8_t response = 0;
    if (!MMC5983_IO_ReadSingleByte(&dev->io, PROD_ID_REG, &response))
    {
        return false;
    }
    return (response == PROD_ID);
}

// --- Shadow Register Management ---

static uint8_t *MMC5983_GetShadowPtr(MMC5983MA_t *dev, uint8_t registerAddress)
{
    switch (registerAddress)
    {
    case INT_CTRL_0_REG: return &dev->shadow.internalControl0;
    case INT_CTRL_1_REG: return &dev->shadow.internalControl1;
    case INT_CTRL_2_REG: return &dev->shadow.internalControl2;
    case INT_CTRL_3_REG: return &dev->shadow.internalControl3;
    default: return NULL;
    }
}

static bool MMC5983_SetShadowBit(MMC5983MA_t *dev, uint8_t registerAddress, uint8_t bitMask, bool doWrite)
{
    uint8_t *shadowRegister = MMC5983_GetShadowPtr(dev, registerAddress);
    if (shadowRegister == NULL)
    {
        return false;
    }

    *shadowRegister |= bitMask;

    if (doWrite)
    {
        return MMC5983_IO_WriteSingleByte(&dev->io, registerAddress, *shadowRegister);
    }
    return true;
}

static bool MMC5983_ClearShadowBit(MMC5983MA_t *dev, uint8_t registerAddress, uint8_t bitMask, bool doWrite)
{
    uint8_t *shadowRegister = MMC5983_GetShadowPtr(dev, registerAddress);
    if (shadowRegister == NULL)
    {
        return false;
    }

    *shadowRegister &= ~bitMask;

    if (doWrite)
    {
        return MMC5983_IO_WriteSingleByte(&dev->io, registerAddress, *shadowRegister);
    }
    return true;
}

static bool MMC5983_IsShadowBitSet(MMC5983MA_t *dev, uint8_t registerAddress, uint8_t bitMask)
{
    uint8_t *shadowRegister = MMC5983_GetShadowPtr(dev, registerAddress);
    return (shadowRegister != NULL) && ((*shadowRegister & bitMask) != 0);
}

// --- Status & Measurements ---

static bool MMC5983_IsMeasDone(MMC5983MA_t *dev)
{
    return MMC5983_IO_IsBitSet(&dev->io, STATUS_REG, MEAS_M_DONE);
}

bool MMC5983_ClearMeasDoneInterrupt(MMC5983MA_t *dev, uint8_t measMask)
{
    // STATUS_REG bits (MEAS_M_DONE / MEAS_T_DONE) are Write-1-to-Clear
    return MMC5983_IO_WriteSingleByte(&dev->io, STATUS_REG, measMask);
}

bool MMC5983_GetMeasurementXYZ(MMC5983MA_t *dev, uint32_t *x, uint32_t *y, uint32_t *z)
{
    // Clear any stale done flag before triggering single-shot
    MMC5983_ClearMeasDoneInterrupt(dev, MEAS_M_DONE);

    // Trigger single-shot measurement (TM_M)
    if (!MMC5983_SetShadowBit(dev, INT_CTRL_0_REG, TM_M, true))
    {
        MMC5983_ClearShadowBit(dev, INT_CTRL_0_REG, TM_M, false);
        return false;
    }

    // Wait for completion or timeout
    uint16_t timeOut = MMC5983_GetTimeout(dev);
    bool done = false;
    while (timeOut > 0)
    {
        vTaskDelay(pdMS_TO_TICKS(1));
        done = MMC5983_IsMeasDone(dev);
        if (done)
        {
            break;
        }
        timeOut--;
    }

    // TM_M self-clears on chip; clear in shadow only
    MMC5983_ClearShadowBit(dev, INT_CTRL_0_REG, TM_M, false);

    if (!done)
    {
        return false;
    }

    return MMC5983_ReadFieldsXYZ(dev, x, y, z);
}

bool MMC5983_ReadFieldsXYZ(MMC5983MA_t *dev, uint32_t *x, uint32_t *y, uint32_t *z)
{
    uint8_t buffer[7] = {0};

    // Burst read 7 bytes starting from X_OUT_0_REG (0x00..0x06)
    if (MMC5983_IO_ReadMultipleBytes(&dev->io, X_OUT_0_REG, buffer, 7))
    {
        *x = ((uint32_t)buffer[0] << 10) | ((uint32_t)buffer[1] << 2) | ((buffer[6] >> 6) & 0x03);
        *y = ((uint32_t)buffer[2] << 10) | ((uint32_t)buffer[3] << 2) | ((buffer[6] >> 4) & 0x03);
        *z = ((uint32_t)buffer[4] << 10) | ((uint32_t)buffer[5] << 2) | ((buffer[6] >> 2) & 0x03);

        // Clear MEAS_M_DONE so next poll detects a fresh sample
        MMC5983_ClearMeasDoneInterrupt(dev, MEAS_M_DONE);
        return true;
    }
    return false;
}

// --- Configuration & Utils ---

bool MMC5983_SoftReset(MMC5983MA_t *dev)
{
    bool success = MMC5983_SetShadowBit(dev, INT_CTRL_1_REG, SW_RST, true);
    // Chip resets all control registers to 0; mirror that in shadow memory
    dev->shadow.internalControl0 = 0;
    dev->shadow.internalControl1 = 0;
    dev->shadow.internalControl2 = 0;
    dev->shadow.internalControl3 = 0;
    vTaskDelay(pdMS_TO_TICKS(15));
    return success;
}

static bool MMC5983_PulseCtrl0Bit(MMC5983MA_t *dev, uint8_t bitMask)
{
    bool success = MMC5983_SetShadowBit(dev, INT_CTRL_0_REG, bitMask, true);
    MMC5983_ClearShadowBit(dev, INT_CTRL_0_REG, bitMask, false);
    /* 2 ticks @ 1 kHz guarantees >= 1.0 ms (1.0..2.0 ms) for internal SET/RESET cap recharge */
    vTaskDelay(pdMS_TO_TICKS(2));
    return success;
}

bool MMC5983_PerformSetOperation(MMC5983MA_t *dev)
{
    return MMC5983_PulseCtrl0Bit(dev, SET_OPERATION);
}

bool MMC5983_PerformResetOperation(MMC5983MA_t *dev)
{
    return MMC5983_PulseCtrl0Bit(dev, RESET_OPERATION);
}

bool MMC5983_DegaussAndMeasureOffset(MMC5983MA_t *dev,
                                     float field_uT[3],
                                     float offset_uT[3],
                                     bool restore_auto_sr)
{
    uint32_t setX = 0, setY = 0, setZ = 0;
    uint32_t rstX = 0, rstY = 0, rstZ = 0;

    /* Temporarily disable AUTO_SR_EN so chip preserves manual SET/RESET polarity */
    MMC5983_DisableAutomaticSetReset(dev);

    bool ok_set = MMC5983_PerformSetOperation(dev);
    vTaskDelay(pdMS_TO_TICKS(3)); /* Extra recharge margin (~5 ms total) before TM_M */
    if (ok_set)
    {
        ok_set = MMC5983_GetMeasurementXYZ(dev, &setX, &setY, &setZ);
    }

    bool ok_rst = MMC5983_PerformResetOperation(dev);
    vTaskDelay(pdMS_TO_TICKS(3)); /* Extra recharge margin (~5 ms total) before TM_M */
    if (ok_rst)
    {
        ok_rst = MMC5983_GetMeasurementXYZ(dev, &rstX, &rstY, &rstZ);
    }

    /* Leave sensor magnetized in positive SET polarity */
    MMC5983_PerformSetOperation(dev);

    if (restore_auto_sr)
    {
        MMC5983_EnableAutomaticSetReset(dev);
    }

    if (!ok_set || !ok_rst)
    {
        return false;
    }

    float set_uT[3] = {
        MMC5983_RawToMicroTesla(setX),
        MMC5983_RawToMicroTesla(setY),
        MMC5983_RawToMicroTesla(setZ)
    };
    float rst_uT[3] = {
        MMC5983_RawToMicroTesla(rstX),
        MMC5983_RawToMicroTesla(rstY),
        MMC5983_RawToMicroTesla(rstZ)
    };

    for (int i = 0; i < 3; i++)
    {
        if (field_uT != NULL)
        {
            field_uT[i] = 0.5f * (set_uT[i] - rst_uT[i]);
        }
        if (offset_uT != NULL)
        {
            offset_uT[i] = 0.5f * (set_uT[i] + rst_uT[i]);
        }
    }

    return true;
}

bool MMC5983_EnableAutomaticSetReset(MMC5983MA_t *dev)
{
    return MMC5983_SetShadowBit(dev, INT_CTRL_0_REG, AUTO_SR_EN, true);
}

bool MMC5983_DisableAutomaticSetReset(MMC5983MA_t *dev)
{
    return MMC5983_ClearShadowBit(dev, INT_CTRL_0_REG, AUTO_SR_EN, true);
}

bool MMC5983_SetFilterBandwidth(MMC5983MA_t *dev, uint16_t bandwidth)
{
    // Datasheet INT_CTRL_1 [BW1:BW0]:
    // 00 = 100 Hz (8 ms)
    // 01 = 200 Hz (4 ms)
    // 10 = 400 Hz (2 ms)
    // 11 = 800 Hz (0.5 ms)
    bool success = true;
    switch (bandwidth)
    {
    case 800:
        success &= MMC5983_SetShadowBit(dev, INT_CTRL_1_REG, BW0, false);
        success &= MMC5983_SetShadowBit(dev, INT_CTRL_1_REG, BW1, true);
        break;
    case 400:
        success &= MMC5983_ClearShadowBit(dev, INT_CTRL_1_REG, BW0, false);
        success &= MMC5983_SetShadowBit(dev, INT_CTRL_1_REG, BW1, true);
        break;
    case 200:
        success &= MMC5983_SetShadowBit(dev, INT_CTRL_1_REG, BW0, false);
        success &= MMC5983_ClearShadowBit(dev, INT_CTRL_1_REG, BW1, true);
        break;
    case 100:
    default:
        success &= MMC5983_ClearShadowBit(dev, INT_CTRL_1_REG, BW0, false);
        success &= MMC5983_ClearShadowBit(dev, INT_CTRL_1_REG, BW1, true);
        break;
    }
    return success;
}

uint16_t MMC5983_GetFilterBandwidth(MMC5983MA_t *dev)
{
    bool bw0 = MMC5983_IsShadowBitSet(dev, INT_CTRL_1_REG, BW0);
    bool bw1 = MMC5983_IsShadowBitSet(dev, INT_CTRL_1_REG, BW1);

    if (!bw1 && !bw0) return 100;
    if (!bw1 && bw0)  return 200;
    if (bw1 && !bw0)  return 400;
    return 800;
}

static uint16_t MMC5983_GetTimeout(MMC5983MA_t *dev)
{
    uint16_t bw = MMC5983_GetFilterBandwidth(dev);
    return (800 / bw) * 4 + 10;
}
