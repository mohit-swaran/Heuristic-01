/*
 * MMC5983MA.h
 *
 *  Created on: Feb 1, 2026
 *      Author: mohit
 */

#ifndef INC_MMC5983MA_H_
#define INC_MMC5983MA_H_


#include "MMC5983MA_IO.h" // Include our HAL IO layer
#include "MMC5983MA_CONST.h"
#include <stdint.h>
#include <stdbool.h>


typedef struct {
    MMC5983MA_IO_t io; // The low-level IO handle (SPI + CS)

    // Shadow Registers (to minimize SPI reads for Write-Only registers)
    struct {
        uint8_t internalControl0;
        uint8_t internalControl1;
        uint8_t internalControl2;
        uint8_t internalControl3;
    } shadow;

} MMC5983MA_t;

/* Error Codes */
typedef enum {
    MMC5983MA_OK = 1,
    MMC5983MA_ERROR_SPI,
    MMC5983MA_ERROR_TIMEOUT,
    MMC5983MA_ERROR_ID_MISMATCH
} MMC5983MA_Status;

/* Function Prototypes */

// --- Initialization ---
MMC5983MA_Status MMC5983_Init(MMC5983MA_t *dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin);
bool MMC5983_IsConnected(MMC5983MA_t *dev);
bool MMC5983_SoftReset(MMC5983MA_t *dev);

// --- Measurements ---
bool MMC5983_GetMeasurementXYZ(MMC5983MA_t *dev, uint32_t *x, uint32_t *y, uint32_t *z);
bool MMC5983_ReadFieldsXYZ(MMC5983MA_t *dev, uint32_t *x, uint32_t *y, uint32_t *z);

/* Convert 18-bit unsigned MMC5983MA reading (±8 Gauss = ±800 uT full scale) to microTesla */
static inline float MMC5983_RawToMicroTesla(uint32_t raw)
{
    return (((float)raw - 131072.0f) / 131072.0f) * 800.0f;
}

// --- Configuration (SET/RESET & Bandwidth) ---
bool MMC5983_PerformSetOperation(MMC5983MA_t *dev);
bool MMC5983_PerformResetOperation(MMC5983MA_t *dev);
bool MMC5983_DegaussAndMeasureOffset(MMC5983MA_t *dev,
                                     float field_uT[3],
                                     float offset_uT[3],
                                     bool restore_auto_sr);

bool MMC5983_SetFilterBandwidth(MMC5983MA_t *dev, uint16_t bandwidth);
uint16_t MMC5983_GetFilterBandwidth(MMC5983MA_t *dev);

bool MMC5983_EnableAutomaticSetReset(MMC5983MA_t *dev);
bool MMC5983_DisableAutomaticSetReset(MMC5983MA_t *dev);

bool MMC5983_ClearMeasDoneInterrupt(MMC5983MA_t *dev, uint8_t measMask);

#endif /* INC_MMC5983MA_H_ */
