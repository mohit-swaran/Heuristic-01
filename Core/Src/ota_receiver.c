/**
  ******************************************************************************
  * @file           : ota_receiver.c
  * @brief          : Application-side OTA image confirmation and USART1 binary
  *                   receiver (writes Slot B Sectors 6-7 + Sector 1 PENDING).
  ******************************************************************************
  */

#include "ota_receiver.h"
#include "task_handler.h"

#include <stdio.h>
#include <string.h>

#define OTA_IDLE_TIMEOUT_MS  15000U
#define OTA_BYTE_TIMEOUT_MS  250U

typedef struct {
    uint8_t  type;
    uint16_t len;
    uint16_t seq;
    uint8_t  payload[OTA_MAX_PAYLOAD];
} AppOtaPkt_t;

typedef enum {
    OTA_RECV_OK = 0,
    OTA_RECV_ERR,
    OTA_RECV_TIMEOUT
} OtaRecvStatus_t;

static inline void OTA_KickWatchdog(void)
{
    IWDG->KR = 0xAAAAU;
}

static void OTA_FlashDisableDCache(void)
{
    /* Disable & reset 128-bit ART DCache BEFORE multi-word programming so word read-back
     * verification never hits a stale 0xFFFFFFFF cache line loaded by an earlier word. */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    __DSB();
    __ISB();
}

static void OTA_FlashFlushAndEnableCaches(void)
{
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_INSTRUCTION_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    __HAL_FLASH_INSTRUCTION_CACHE_RESET();
    __HAL_FLASH_DATA_CACHE_ENABLE();
    __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
    __DSB();
    __ISB();
}

static bool OTA_FlashEraseSector(uint32_t sector)
{
    if ((sector == 0U) || (sector > 7U)) {
        return false; /* NEVER touch Sector 0 (Bootloader) */
    }
    OTA_KickWatchdog();

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3; /* 2.7-3.6V, 32-bit parallelism */
    erase.Sector       = sector;
    erase.NbSectors    = 1U;

    uint32_t sector_err = 0U;
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sector_err);
    OTA_KickWatchdog();
    return (st == HAL_OK) && (sector_err == 0xFFFFFFFFUL);
}

static bool OTA_FlashProgramWord(uint32_t addr, uint32_t word)
{
    if ((addr < OTA_META_ADDR) || (addr >= (OTA_SLOT_B_ADDR + OTA_SLOT_B_MAX_SIZE)) || ((addr & 3UL) != 0UL)) {
        return false;
    }
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, word) != HAL_OK) {
        return false;
    }
    return (*(const volatile uint32_t *)(uintptr_t)addr == word);
}

static bool OTA_WriteMeta(const OtaMeta_t *meta_in)
{
    OtaMeta_t meta = *meta_in;
    meta.magic = OTA_META_MAGIC;
    meta.meta_crc32 = OTA_MetaComputeCRC(&meta);

    OTA_FlashDisableDCache();
    if (HAL_FLASH_Unlock() != HAL_OK) {
        OTA_FlashFlushAndEnableCaches();
        return false;
    }

    bool ok = OTA_FlashEraseSector(OTA_META_SECTOR);
    if (ok) {
        const uint8_t *raw = (const uint8_t *)&meta;
        for (size_t off = 0; off < sizeof(OtaMeta_t); off += 4U) {
            if (!OTA_FlashProgramWord(OTA_META_ADDR + (uint32_t)off, OTA_ReadU32LE(&raw[off]))) {
                ok = false;
                break;
            }
        }
    }

    HAL_FLASH_Lock();
    OTA_FlashFlushAndEnableCaches();
    return ok;
}

void OTA_ConfirmCurrentImage(void)
{
    OtaMeta_t meta;
    memcpy(&meta, (const void *)OTA_META_ADDR, sizeof(OtaMeta_t));

    if (!OTA_MetaIsValid(&meta) || (meta.state != OTA_STATE_TRIAL)) {
        return; /* Already CONFIRMED or blank factory Sector 1 -> fast no-op */
    }

    meta.state = OTA_STATE_CONFIRMED;
    meta.boot_attempts = 0UL;
    if (OTA_WriteMeta(&meta)) {
        printf(">>> OTA Firmware CONFIRMED (size=%lu B, crc=0x%08lX) <<<\r\n",
               (unsigned long)meta.image_size,
               (unsigned long)meta.image_crc32);
    } else {
        printf(">>> OTA Confirm Flash Write FAILED <<<\r\n");
    }
}

/* ==========================================================================
 * DIRECT POLLING USART1 HELPERS (used only while main_task owns USART1 at max prio)
 * ========================================================================== */
static void OTA_UartWriteBytes(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        while ((USART1->SR & USART_SR_TXE) == 0U) {
        }
        USART1->DR = buf[i];
    }
    while ((USART1->SR & USART_SR_TC) == 0U) {
    }
}

static bool OTA_UartReadByte(uint8_t *out, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    while (1) {
        uint32_t sr = USART1->SR;
        if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U) {
            (void)USART1->DR;
            continue;
        }
        if ((sr & USART_SR_RXNE) != 0U) {
            *out = (uint8_t)(USART1->DR & 0xFFU);
            return true;
        }
        if ((HAL_GetTick() - start) >= timeout_ms) {
            return false;
        }
        OTA_KickWatchdog();
    }
}

static void OTA_SendReply(uint8_t type, uint16_t seq, uint8_t code)
{
    uint8_t frame[10];
    frame[0] = OTA_SYNC0;
    frame[1] = OTA_SYNC1;
    frame[2] = type;
    frame[3] = 1U;
    frame[4] = 0U;
    frame[5] = (uint8_t)(seq & 0xFFU);
    frame[6] = (uint8_t)((seq >> 8) & 0xFFU);
    frame[7] = code;
    uint16_t crc = OTA_CRC16(&frame[2], 6U);
    frame[8] = (uint8_t)(crc & 0xFFU);
    frame[9] = (uint8_t)((crc >> 8) & 0xFFU);
    OTA_UartWriteBytes(frame, sizeof(frame));
}

static OtaRecvStatus_t OTA_RecvPacket(AppOtaPkt_t *pkt, uint32_t first_byte_timeout_ms)
{
    uint32_t start = HAL_GetTick();
    uint8_t b = 0U;
    bool got_sync0 = false;

    while (1) {
        uint32_t elapsed = HAL_GetTick() - start;
        if (elapsed >= first_byte_timeout_ms) {
            return OTA_RECV_TIMEOUT;
        }
        if (!OTA_UartReadByte(&b, first_byte_timeout_ms - elapsed)) {
            return OTA_RECV_TIMEOUT;
        }
        if (got_sync0) {
            if (b == OTA_SYNC1) {
                break;
            }
            got_sync0 = (b == OTA_SYNC0);
        } else {
            got_sync0 = (b == OTA_SYNC0);
        }
    }

    uint8_t hdr[5];
    for (uint8_t i = 0; i < 5U; i++) {
        if (!OTA_UartReadByte(&hdr[i], OTA_BYTE_TIMEOUT_MS)) {
            return OTA_RECV_ERR;
        }
    }

    pkt->type = hdr[0];
    pkt->len  = OTA_ReadU16LE(&hdr[1]);
    pkt->seq  = OTA_ReadU16LE(&hdr[3]);
    if (pkt->len > OTA_MAX_PAYLOAD) {
        OTA_SendReply(OTA_PKT_NACK, pkt->seq, OTA_ERR_BOUNDS);
        return OTA_RECV_ERR;
    }

    for (uint16_t i = 0; i < pkt->len; i++) {
        if (!OTA_UartReadByte(&pkt->payload[i], OTA_BYTE_TIMEOUT_MS)) {
            return OTA_RECV_ERR;
        }
    }

    uint8_t crc_bytes[2];
    if (!OTA_UartReadByte(&crc_bytes[0], OTA_BYTE_TIMEOUT_MS) ||
        !OTA_UartReadByte(&crc_bytes[1], OTA_BYTE_TIMEOUT_MS)) {
        return OTA_RECV_ERR;
    }

    uint16_t crc_calc = OTA_CRC16(hdr, 5U);
    for (uint16_t i = 0; i < pkt->len; i++) {
        crc_calc ^= (uint16_t)((uint16_t)pkt->payload[i] << 8);
        for (uint8_t bit = 0; bit < 8U; bit++) {
            crc_calc = ((crc_calc & 0x8000U) != 0U)
                       ? (uint16_t)((crc_calc << 1) ^ 0x1021U)
                       : (uint16_t)(crc_calc << 1);
        }
    }

    if (crc_calc != OTA_ReadU16LE(crc_bytes)) {
        OTA_SendReply(OTA_PKT_NACK, pkt->seq, OTA_ERR_CRC);
        return OTA_RECV_ERR;
    }

    return OTA_RECV_OK;
}

void OTA_RunBlockingSession(void)
{
    static AppOtaPkt_t pkt; /* RX packet buffer (.bss, keeps 266 B off main_task stack) | W: OTA_RecvPacket | R: OTA_RunBlockingSession */

    /* 1. Safe-stop motors and quiesce all streaming/dynamic tasks */
    motors_armed = false;
    telemetry_enabled = false;
    heading_test_enabled = false;
    joystick_mode = false;
    motioncal_stream_enabled = false;
    Move_MotorA(0);
    Move_MotorB(0);
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

    vTaskDelay(pdMS_TO_TICKS(60));

    /* 2. Take exclusive ownership of USART1 */
    if (!SysComm_AcquireUartExclusive(500U)) {
        printf(">>> OTA Failed: UART busy <<<\r\n");
        return;
    }

    /* Raise priority to highest in FreeRTOS so 460800 baud RX polling never suffers ORE */
    UBaseType_t orig_prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1U);

    HAL_UART_AbortReceive(&huart1);
    rx_index = 0U;
    if ((USART1->SR & (USART_SR_RXNE | USART_SR_ORE)) != 0U) {
        (void)USART1->DR;
    }

    /* Announce ready to host uploader */
    OTA_SendReply(OTA_PKT_ACK, 0U, OTA_ERR_OK);

    bool in_session = false;
    uint32_t expected_size = 0UL;
    uint32_t expected_crc32 = 0UL;
    uint32_t expected_offset = 0UL;
    uint32_t last_activity_ms = HAL_GetTick();

    while (1) {
        OTA_KickWatchdog();
        uint32_t idle_ms = HAL_GetTick() - last_activity_ms;
        if (idle_ms >= OTA_IDLE_TIMEOUT_MS) {
            break; /* 15 s without a valid packet -> cleanly abort and resume normal operation */
        }

        OtaRecvStatus_t rstat = OTA_RecvPacket(&pkt, OTA_IDLE_TIMEOUT_MS - idle_ms);
        if (rstat == OTA_RECV_TIMEOUT) {
            break;
        }
        if (rstat == OTA_RECV_ERR) {
            continue; /* NACK already sent; stay in session so host can retry */
        }
        last_activity_ms = HAL_GetTick();

        if (pkt.type == OTA_PKT_SYNC) {
            if ((pkt.len == 4U) && (OTA_ReadU32LE(pkt.payload) == OTA_SYNC_MAGIC)) {
                in_session = false;
                expected_offset = 0UL;
                OTA_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
            } else {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
            }
        } else if (pkt.type == OTA_PKT_BEGIN) {
            if (pkt.len != 8U) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }
            uint32_t img_size = OTA_ReadU32LE(&pkt.payload[0]);
            uint32_t img_crc  = OTA_ReadU32LE(&pkt.payload[4]);
            if ((img_size < 64UL) || (img_size > OTA_SLOT_A_MAX_SIZE) || ((img_size & 3UL) != 0UL)) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }

            OTA_FlashDisableDCache();
            bool ok = (HAL_FLASH_Unlock() == HAL_OK);
            if (ok) {
                ok = OTA_FlashEraseSector(OTA_SLOT_B_FIRST_SECTOR);
                if (ok && (img_size > (128UL * 1024UL))) {
                    ok = OTA_FlashEraseSector(OTA_SLOT_B_LAST_SECTOR);
                }
                HAL_FLASH_Lock();
            }
            OTA_FlashFlushAndEnableCaches();

            if (!ok) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_FLASH);
                continue;
            }

            expected_size = img_size;
            expected_crc32 = img_crc;
            expected_offset = 0UL;
            in_session = true;
            OTA_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
        } else if (pkt.type == OTA_PKT_CHUNK) {
            if (!in_session) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
                continue;
            }
            if ((pkt.len < 8U) || (((pkt.len - 4U) & 3U) != 0U)) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }
            uint32_t offset = OTA_ReadU32LE(&pkt.payload[0]);
            uint32_t data_len = (uint32_t)(pkt.len - 4U);
            if ((offset > expected_size) || (data_len > (expected_size - offset))) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }

            /* Idempotent retry handling if previous ACK was lost */
            if ((offset + data_len) == expected_offset) {
                bool match = (memcmp((const void *)(OTA_SLOT_B_ADDR + offset), &pkt.payload[4], data_len) == 0);
                OTA_SendReply(match ? OTA_PKT_ACK : OTA_PKT_NACK, pkt.seq, match ? OTA_ERR_OK : OTA_ERR_SEQ);
                continue;
            }

            if (offset != expected_offset) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_SEQ);
                continue;
            }

            /* Early vector table check on chunk 0 */
            if (offset == 0UL) {
                uint32_t msp = OTA_ReadU32LE(&pkt.payload[4]);
                uint32_t rst = OTA_ReadU32LE(&pkt.payload[8]);
                if (!OTA_ValidateVectors(msp, rst)) {
                    OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_VECTOR);
                    continue;
                }
            }

            OTA_FlashDisableDCache();
            bool ok = (HAL_FLASH_Unlock() == HAL_OK);
            if (ok) {
                for (uint32_t i = 0; i < data_len; i += 4U) {
                    if (!OTA_FlashProgramWord(OTA_SLOT_B_ADDR + offset + i, OTA_ReadU32LE(&pkt.payload[4U + i]))) {
                        ok = false;
                        break;
                    }
                }
                HAL_FLASH_Lock();
            }
            OTA_FlashFlushAndEnableCaches();

            if (!ok) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_FLASH);
                continue;
            }

            expected_offset += data_len;
            OTA_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
        } else if (pkt.type == OTA_PKT_COMMIT) {
            if (!in_session || (expected_offset != expected_size)) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
                continue;
            }

            OTA_FlashFlushAndEnableCaches();
            uint32_t msp = *(const volatile uint32_t *)(OTA_SLOT_B_ADDR + 0UL);
            uint32_t rst = *(const volatile uint32_t *)(OTA_SLOT_B_ADDR + 4UL);
            if (!OTA_ValidateVectors(msp, rst)) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_VECTOR);
                in_session = false;
                continue;
            }

            uint32_t actual_crc = OTA_CRC32((const uint8_t *)OTA_SLOT_B_ADDR, expected_size);
            if (actual_crc != expected_crc32) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_CRC);
                in_session = false;
                continue;
            }

            OtaMeta_t meta = {
                .magic = OTA_META_MAGIC,
                .state = OTA_STATE_PENDING,
                .image_size = expected_size,
                .image_crc32 = expected_crc32,
                .boot_attempts = OTA_DEFAULT_TRIAL_BOOTS,
                .meta_crc32 = 0UL
            };
            if (!OTA_WriteMeta(&meta)) {
                OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_FLASH);
                in_session = false;
                continue;
            }

            OTA_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
            uint32_t wait_start = HAL_GetTick();
            while ((HAL_GetTick() - wait_start) < 50U) {
                OTA_KickWatchdog();
            }
            NVIC_SystemReset();
        } else if (pkt.type == OTA_PKT_ABORT) {
            OTA_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
            break;
        } else {
            OTA_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
        }
    }

    /* Cleanly restore normal UART RX interrupt and FreeRTOS task priority */
    rx_index = 0U;
    if ((USART1->SR & (USART_SR_RXNE | USART_SR_ORE)) != 0U) {
        (void)USART1->DR;
    }
    HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    vTaskPrioritySet(NULL, orig_prio);
    SysComm_ReleaseUartExclusive();
    printf(">>> OTA Aborted, normal operation resumed <<<\r\n");
}
