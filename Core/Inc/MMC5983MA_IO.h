/*
 * MMC5983MA_IO.h
 *
 *  Created on: Feb 1, 2026
 *      Author: mohit
 */

#ifndef INC_MMC5983MA_IO_H_
#define INC_MMC5983MA_IO_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    SPI_HandleTypeDef *spiHandle; // Pointer to the HAL SPI handle (e.g., &hspi1)
    GPIO_TypeDef *csPort;         // GPIO Port for Chip Select (e.g., GPIOB)
    uint16_t csPin;               // GPIO Pin for Chip Select (e.g., GPIO_PIN_9)
} MMC5983MA_IO_t;

/* Function Prototypes */

bool MMC5983_IO_ReadSingleByte(MMC5983MA_IO_t *io, uint8_t registerAddress, uint8_t *value);
bool MMC5983_IO_WriteSingleByte(MMC5983MA_IO_t *io, uint8_t registerAddress, uint8_t value);
bool MMC5983_IO_ReadMultipleBytes(MMC5983MA_IO_t *io, uint8_t registerAddress, uint8_t *buffer, uint8_t length);
bool MMC5983_IO_IsBitSet(MMC5983MA_IO_t *io, uint8_t registerAddress, uint8_t bitMask);

#endif /* INC_MMC5983MA_IO_H_ */
