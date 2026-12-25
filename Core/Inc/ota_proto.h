/**
  ******************************************************************************
  * @file           : ota_proto.h
  * @brief          : Shared STM32F411CEUx OTA Flash map, metadata layout,
  *                   wire protocol constants, CRC-16/CRC-32, and vector check.
  *                   Used by BOTH Bootloader/ and Heuristic-01 application.
  ******************************************************************************
  */

#ifndef INC_OTA_PROTO_H_
#define INC_OTA_PROTO_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ==========================================================================
 * STM32F411CEUx (512 KB Flash, 128 KB SRAM) Sector Layout (RM0383 Table 5)
 *   Sector 0: 0x08000000 .. 0x08003FFF ( 16 KB) -> Immutable Bootloader
 *   Sector 1: 0x08004000 .. 0x08007FFF ( 16 KB) -> OTA Metadata (OtaMeta_t)
 *   Sectors 2-5: 0x08008000 .. 0x0803FFFF (224 KB) -> Slot A (Active App)
 *   Sectors 6-7: 0x08040000 .. 0x0807FFFF (256 KB) -> Slot B (Staging App)
 * ========================================================================== */
#define OTA_BL_ADDR             0x08000000UL
#define OTA_BL_MAX_SIZE         (16UL * 1024UL)

#define OTA_META_ADDR           0x08004000UL
#define OTA_META_SECTOR         1U

#define OTA_SLOT_A_ADDR         0x08008000UL
#define OTA_SLOT_A_MAX_SIZE     (224UL * 1024UL) /* 0x38000 */
#define OTA_SLOT_A_FIRST_SECTOR 2U
#define OTA_SLOT_A_LAST_SECTOR  5U

#define OTA_SLOT_B_ADDR         0x08040000UL
#define OTA_SLOT_B_MAX_SIZE     (256UL * 1024UL)
#define OTA_SLOT_B_FIRST_SECTOR 6U
#define OTA_SLOT_B_LAST_SECTOR  7U

#define OTA_SRAM_START          0x20000400UL
#define OTA_SRAM_END            0x20020000UL

/* ==========================================================================
 * Sector 1 Metadata Structure (24 bytes, packed, explicit non-0xFFFFFFFF states)
 * ========================================================================== */
#define OTA_META_MAGIC          0x4F544131UL /* "OTA1" */
#define OTA_STATE_CONFIRMED     0x434F4E46UL /* "CONF" */
#define OTA_STATE_PENDING       0x50454E44UL /* "PEND" */
#define OTA_STATE_TRIAL         0x54524941UL /* "TRIA" */
#define OTA_DEFAULT_TRIAL_BOOTS 3UL

typedef struct __attribute__((packed)) {
    uint32_t magic;          /* OTA_META_MAGIC */
    uint32_t state;          /* OTA_STATE_CONFIRMED / PENDING / TRIAL */
    uint32_t image_size;     /* Firmware size in bytes (4-byte aligned, <= 224 KB) */
    uint32_t image_crc32;    /* IEEE 802.3 CRC-32 of Slot B / Slot A firmware */
    uint32_t boot_attempts;  /* Remaining trial boots before Rescue Mode */
    uint32_t meta_crc32;     /* IEEE 802.3 CRC-32 over bytes [0 .. 19] */
} OtaMeta_t;

_Static_assert(sizeof(OtaMeta_t) == 24U, "OtaMeta_t size mismatch");

/* ==========================================================================
 * Wire Framing (Little-Endian)
 *   [0]      sync0   (0xAA)
 *   [1]      sync1   (0x55)
 *   [2]      type    (OTA_PKT_*)
 *   [3..4]   len     (uint16_t LE, 0..OTA_MAX_PAYLOAD)
 *   [5..6]   seq     (uint16_t LE)
 *   [7..7+L-1] payload
 *   [7+L..8+L] crc16 (CRC-16/CCITT-FALSE over bytes [2 .. 6+L])
 * ========================================================================== */
#define OTA_SYNC0               0xAAU
#define OTA_SYNC1               0x55U
#define OTA_CHUNK_SIZE          256U
#define OTA_MAX_PAYLOAD         260U /* 4 B offset + 256 B data */
#define OTA_SYNC_MAGIC          0x4830314FUL /* "H01O" */

/* Packet types */
#define OTA_PKT_SYNC            0xF0U
#define OTA_PKT_BEGIN           0xF1U
#define OTA_PKT_CHUNK           0xF2U
#define OTA_PKT_COMMIT          0xF3U
#define OTA_PKT_ACK             0xF4U
#define OTA_PKT_NACK            0xF5U
#define OTA_PKT_ABORT           0xF6U

/* ACK / NACK status & error codes */
#define OTA_ERR_OK              0U
#define OTA_ERR_CRC             1U
#define OTA_ERR_SEQ             2U
#define OTA_ERR_BOUNDS          3U
#define OTA_ERR_VECTOR          4U
#define OTA_ERR_FLASH           5U
#define OTA_ERR_ARMED           6U
#define OTA_ERR_STATE           7U

/* ==========================================================================
 * Inline Helpers (CRC-16/CCITT-FALSE, IEEE 802.3 CRC-32, Vector & Meta checks)
 * ========================================================================== */

/* CRC-16/CCITT-FALSE: poly = 0x1021, init = 0xFFFF ("123456789" -> 0x29B1) */
static inline uint16_t OTA_CRC16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* Incremental IEEE 802.3 CRC-32 (matches Python zlib.crc32; pass init = 0xFFFFFFFFUL,
 * final result = ~crc; check vector "123456789" -> 0xCBF43926UL) */
static inline uint32_t OTA_CRC32_Update(uint32_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if ((crc & 1UL) != 0UL) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static inline uint32_t OTA_CRC32(const uint8_t *data, size_t len)
{
    return ~OTA_CRC32_Update(0xFFFFFFFFUL, data, len);
}

/* Validate Slot A Cortex-M4 vector table (word 0 = MSP in SRAM, word 1 = Thumb Reset_Handler in Slot A) */
static inline bool OTA_ValidateVectors(uint32_t msp, uint32_t reset_handler)
{
    bool msp_ok = (msp >= OTA_SRAM_START) &&
                  (msp <= OTA_SRAM_END) &&
                  ((msp & 0x3UL) == 0UL);
    bool rst_ok = (reset_handler >= (OTA_SLOT_A_ADDR + 1UL)) &&
                  (reset_handler < (OTA_SLOT_A_ADDR + OTA_SLOT_A_MAX_SIZE)) &&
                  ((reset_handler & 0x1UL) == 1UL);
    return msp_ok && rst_ok;
}

static inline uint32_t OTA_MetaComputeCRC(const OtaMeta_t *meta)
{
    return OTA_CRC32((const uint8_t *)meta, sizeof(OtaMeta_t) - sizeof(uint32_t));
}

static inline bool OTA_MetaIsValid(const OtaMeta_t *meta)
{
    if (meta->magic != OTA_META_MAGIC) {
        return false;
    }
    if ((meta->state != OTA_STATE_CONFIRMED) &&
        (meta->state != OTA_STATE_PENDING) &&
        (meta->state != OTA_STATE_TRIAL)) {
        return false;
    }
    return (OTA_MetaComputeCRC(meta) == meta->meta_crc32);
}

static inline uint16_t OTA_ReadU16LE(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t OTA_ReadU32LE(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

#ifdef __cplusplus
}
#endif

#endif /* INC_OTA_PROTO_H_ */
