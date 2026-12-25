/**
  ******************************************************************************
  * @file           : Bootloader/Src/main.c
  * @brief          : Immutable Sector 0 Bare-Metal CMSIS OTA Bootloader
  *                   for Heuristic-01 (STM32F411CEUx, 512 KB Flash).
  *
  *   - Pure CMSIS (zero HAL bloat, fits in < 6 KB of 16 KB Sector 0)
  *   - HSE 25 MHz -> PLL 96 MHz (HSI 16 MHz automatic fallback)
  *   - USART1 PA9/PA10 AF7 @ 460800 baud (300 ms startup rescue window)
  *   - Safe Slot B -> Slot A copy on PENDING, CRC-32 verify, 3x TRIAL IWDG guard
  *   - Indefinite UART Rescue Mode if Slot A invalid or 3 trial boots exhausted
  ******************************************************************************
  */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32f411xe.h"
#include "ota_proto.h"

#define BL_FLASH_KEY1       0x45670123UL
#define BL_FLASH_KEY2       0xCDEF89ABUL
#define BL_FLASH_SR_ERRORS  (FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | \
                             FLASH_SR_PGPERR | FLASH_SR_PGSERR | FLASH_SR_RDERR)
#define BL_FLASH_SR_ALL     (FLASH_SR_EOP | BL_FLASH_SR_ERRORS)

static volatile uint32_t g_ms_ticks = 0U; /* 1 ms SysTick uptime counter [ms] | W: SysTick_Handler | R: BL_StartTrialWatchdog, BL_DelayMs, BL_UartReadByte, BL_RecvPacket, main */
static uint32_t g_pclk2_hz = 16000000UL;  /* Active APB2 clock [Hz] for USART1 BRR | W: BL_ClockInit | R: BL_UartInit */

void SysTick_Handler(void)
{
    g_ms_ticks++;
}

static inline void BL_KickWatchdog(void)
{
    IWDG->KR = 0xAAAAU;
}

static void BL_StartTrialWatchdog(void)
{
    /* RM0383 §17.3.1 / HAL_IWDG_Init order:
     * 1) Start IWDG + LSI (0xCCCC), 2) Unlock PR/RLR (0x5555), 3) Program PR/RLR,
     * 4) Wait for SR == 0 (register update), 5) Reload counter with new RLR (0xAAAA).
     * LSI ~32 kHz, PR=6 (/256 -> ~125 Hz), RLR=1250 -> ~10 s timeout. */
    IWDG->KR = 0xCCCCU;
    IWDG->KR = 0x5555U;
    IWDG->PR = 6U;
    IWDG->RLR = 1250U;
    uint32_t start = g_ms_ticks;
    while ((IWDG->SR != 0U) && ((g_ms_ticks - start) < 50U)) {
    }
    IWDG->KR = 0xAAAAU;
}

static void BL_DelayMs(uint32_t ms)
{
    uint32_t start = g_ms_ticks;
    while ((g_ms_ticks - start) < ms) {
        BL_KickWatchdog();
    }
}

/* ==========================================================================
 * CLOCKS (HSE 25 MHz -> PLL 96 MHz, HSI 16 MHz fallback) & SYSTICK
 * ========================================================================== */
static void BL_ClockInit(void)
{
    /* Enable FPU if compiled with hard-float (harmless if unused) */
    SCB->CPACR |= ((3UL << 20) | (3UL << 22));
    __DSB();
    __ISB();

    /* Enable PWR clock and Voltage Scale 1 (required for 96 MHz on STM32F411) */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;

    /* Try HSE 25 MHz */
    RCC->CR |= RCC_CR_HSEON;
    uint32_t timeout = 200000UL;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout > 0U)) {
        timeout--;
    }

    if ((RCC->CR & RCC_CR_HSERDY) != 0U) {
        /* Flash 3 WS + Prefetch + ICache + DCache for 96 MHz @ 2.7-3.6V */
        FLASH->ACR = FLASH_ACR_LATENCY_3WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

        /* PLL: HSE=25 MHz, M=25 (1 MHz), N=192 (192 MHz), P=2 (bits 00 -> 96 MHz), Q=4 (48 MHz) */
        RCC->PLLCFGR = (25UL << RCC_PLLCFGR_PLLM_Pos) |
                       (192UL << RCC_PLLCFGR_PLLN_Pos) |
                       (0UL << RCC_PLLCFGR_PLLP_Pos) |
                       RCC_PLLCFGR_PLLSRC_HSE |
                       (4UL << RCC_PLLCFGR_PLLQ_Pos);

        /* AHB = /1 (96 MHz), APB1 = /2 (48 MHz), APB2 = /1 (96 MHz) */
        RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

        RCC->CR |= RCC_CR_PLLON;
        timeout = 200000UL;
        while (((RCC->CR & RCC_CR_PLLRDY) == 0U) && (timeout > 0U)) {
            timeout--;
        }

        if ((RCC->CR & RCC_CR_PLLRDY) != 0U) {
            RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
            timeout = 200000UL;
            while (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) && (timeout > 0U)) {
                timeout--;
            }
            if ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL) {
                g_pclk2_hz = 96000000UL;
                SysTick_Config(96000000UL / 1000UL);
                return;
            }
        }
    }

    /* Fallback: HSI 16 MHz */
    RCC->CFGR = 0UL;
    FLASH->ACR = FLASH_ACR_LATENCY_0WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    g_pclk2_hz = 16000000UL;
    SysTick_Config(16000000UL / 1000UL);
}

/* ==========================================================================
 * USART1 POLLING DRIVER (PA9=TX, PA10=RX, AF7, 460800 8N1)
 * ========================================================================== */
static void BL_UartInit(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    /* PA9 & PA10: Alternate Function (10), Push-Pull, Very High Speed, AF7 */
    GPIOA->MODER &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->MODER |=  ((2UL << (9U * 2U)) | (2UL << (10U * 2U)));
    GPIOA->OSPEEDR |= ((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->PUPDR &= ~((3UL << (9U * 2U)) | (3UL << (10U * 2U)));
    GPIOA->PUPDR |=  (1UL << (10U * 2U)); /* Weak pull-up on RX to prevent idle floating noise */
    GPIOA->AFR[1] &= ~((0xFUL << ((9U - 8U) * 4U)) | (0xFUL << ((10U - 8U) * 4U)));
    GPIOA->AFR[1] |=  ((7UL << ((9U - 8U) * 4U)) | (7UL << ((10U - 8U) * 4U)));

    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->BRR = (g_pclk2_hz + 230400UL) / 460800UL; /* 0x00D0 @ 96 MHz */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

    /* Flush any stale RX byte */
    if ((USART1->SR & (USART_SR_RXNE | USART_SR_ORE)) != 0U) {
        (void)USART1->DR;
    }
}

static void BL_UartWriteBytes(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        while ((USART1->SR & USART_SR_TXE) == 0U) {
        }
        USART1->DR = buf[i];
    }
    while ((USART1->SR & USART_SR_TC) == 0U) {
    }
}

static bool BL_UartReadByte(uint8_t *out, uint32_t timeout_ms)
{
    uint32_t start = g_ms_ticks;
    while (1) {
        uint32_t sr = USART1->SR;
        if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U) {
            (void)USART1->DR; /* Clear overrun/framing/noise error */
            continue;
        }
        if ((sr & USART_SR_RXNE) != 0U) {
            *out = (uint8_t)(USART1->DR & 0xFFU);
            return true;
        }
        if ((g_ms_ticks - start) >= timeout_ms) {
            return false;
        }
        BL_KickWatchdog();
    }
}

/* ==========================================================================
 * INTERNAL FLASH DRIVER (RM0383: 32-bit PSIZE=2, ART DCache-safe programming)
 * ========================================================================== */
static void BL_FlashDisableDCache(void)
{
    /* Disable & reset 128-bit ART DCache BEFORE multi-word programming so read-back
     * verification never hits a stale 0xFFFFFFFF cache line loaded by an earlier word. */
    FLASH->ACR &= ~FLASH_ACR_DCEN;
    FLASH->ACR |= FLASH_ACR_DCRST;
    FLASH->ACR &= ~FLASH_ACR_DCRST;
    __DSB();
    __ISB();
}

static void BL_FlashFlushAndEnableCaches(void)
{
    FLASH->ACR &= ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
    FLASH->ACR |= (FLASH_ACR_ICRST | FLASH_ACR_DCRST);
    FLASH->ACR &= ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST);
    FLASH->ACR |= (FLASH_ACR_ICEN | FLASH_ACR_DCEN);
    __DSB();
    __ISB();
}

static void BL_FlashUnlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0U) {
        FLASH->KEYR = BL_FLASH_KEY1;
        FLASH->KEYR = BL_FLASH_KEY2;
    }
}

static void BL_FlashLock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

static bool BL_FlashEraseSector(uint8_t sector)
{
    if ((sector == 0U) || (sector > 7U)) {
        return false; /* NEVER erase Sector 0 (Bootloader) */
    }
    BL_KickWatchdog();
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
    }
    FLASH->SR = BL_FLASH_SR_ALL;

    /* 32-bit parallelism (PSIZE = 2), sector erase */
    FLASH->CR = (2UL << FLASH_CR_PSIZE_Pos) |
                ((uint32_t)sector << FLASH_CR_SNB_Pos) |
                FLASH_CR_SER;
    FLASH->CR |= FLASH_CR_STRT;
    __DSB();

    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
        BL_KickWatchdog();
    }
    FLASH->CR &= ~(FLASH_CR_SER | FLASH_CR_SNB);

    bool ok = ((FLASH->SR & BL_FLASH_SR_ERRORS) == 0U);
    FLASH->SR = BL_FLASH_SR_ALL;
    return ok;
}

static bool BL_FlashProgramWord(uint32_t addr, uint32_t word)
{
    if ((addr < OTA_META_ADDR) || (addr >= (OTA_SLOT_B_ADDR + OTA_SLOT_B_MAX_SIZE)) || ((addr & 3UL) != 0UL)) {
        return false;
    }
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
    }
    FLASH->SR = BL_FLASH_SR_ALL;

    FLASH->CR = (2UL << FLASH_CR_PSIZE_Pos) | FLASH_CR_PG;
    *(volatile uint32_t *)(uintptr_t)addr = word;
    __DSB();

    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
    }
    FLASH->CR &= ~FLASH_CR_PG;

    bool ok = ((FLASH->SR & BL_FLASH_SR_ERRORS) == 0U);
    FLASH->SR = BL_FLASH_SR_ALL;
    return ok && (*(const volatile uint32_t *)(uintptr_t)addr == word);
}

static bool BL_WriteMeta(const OtaMeta_t *meta_in)
{
    OtaMeta_t meta = *meta_in;
    meta.magic = OTA_META_MAGIC;
    meta.meta_crc32 = OTA_MetaComputeCRC(&meta);

    BL_FlashDisableDCache();
    BL_FlashUnlock();
    bool ok = BL_FlashEraseSector(OTA_META_SECTOR);
    if (ok) {
        const uint8_t *raw = (const uint8_t *)&meta;
        for (size_t off = 0; off < sizeof(OtaMeta_t); off += 4U) {
            if (!BL_FlashProgramWord(OTA_META_ADDR + (uint32_t)off, OTA_ReadU32LE(&raw[off]))) {
                ok = false;
                break;
            }
        }
    }
    BL_FlashLock();
    BL_FlashFlushAndEnableCaches();
    return ok;
}

/* ==========================================================================
 * OTA WIRE FRAMING (matches Core/Src/ota_receiver.c & tools/ota_upload.py)
 * ========================================================================== */
static void BL_SendReply(uint8_t type, uint16_t seq, uint8_t code)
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
    BL_UartWriteBytes(frame, sizeof(frame));
}

typedef struct {
    uint8_t  type;
    uint16_t len;
    uint16_t seq;
    uint8_t  payload[OTA_MAX_PAYLOAD];
} BlOtaPkt_t;

static bool BL_RecvPacket(BlOtaPkt_t *pkt, uint32_t first_byte_timeout_ms)
{
    uint32_t start = g_ms_ticks;
    uint8_t b = 0U;

    /* Scan for 0xAA 0x55 sync within first_byte_timeout_ms */
    bool got_sync0 = false;
    while (1) {
        uint32_t elapsed = g_ms_ticks - start;
        if (elapsed >= first_byte_timeout_ms) {
            return false;
        }
        uint32_t rem = first_byte_timeout_ms - elapsed;
        if (!BL_UartReadByte(&b, rem)) {
            return false;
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
        if (!BL_UartReadByte(&hdr[i], 250U)) {
            return false;
        }
    }

    pkt->type = hdr[0];
    pkt->len  = OTA_ReadU16LE(&hdr[1]);
    pkt->seq  = OTA_ReadU16LE(&hdr[3]);
    if (pkt->len > OTA_MAX_PAYLOAD) {
        BL_SendReply(OTA_PKT_NACK, pkt->seq, OTA_ERR_BOUNDS);
        return false;
    }

    for (uint16_t i = 0; i < pkt->len; i++) {
        if (!BL_UartReadByte(&pkt->payload[i], 250U)) {
            return false;
        }
    }

    uint8_t crc_bytes[2];
    if (!BL_UartReadByte(&crc_bytes[0], 250U) || !BL_UartReadByte(&crc_bytes[1], 250U)) {
        return false;
    }

    uint16_t crc_calc = OTA_CRC16(hdr, 5U);
    /* Continue CRC-16 over payload bytes */
    for (uint16_t i = 0; i < pkt->len; i++) {
        crc_calc ^= (uint16_t)((uint16_t)pkt->payload[i] << 8);
        for (uint8_t bit = 0; bit < 8U; bit++) {
            crc_calc = ((crc_calc & 0x8000U) != 0U)
                       ? (uint16_t)((crc_calc << 1) ^ 0x1021U)
                       : (uint16_t)(crc_calc << 1);
        }
    }

    uint16_t crc_recv = OTA_ReadU16LE(crc_bytes);
    if (crc_calc != crc_recv) {
        BL_SendReply(OTA_PKT_NACK, pkt->seq, OTA_ERR_CRC);
        return false;
    }

    return true;
}

/* ==========================================================================
 * UART RESCUE MODE (writes Slot B + PENDING meta, then returns to install)
 * ========================================================================== */
static void BL_RunRescueMode(bool already_synced, uint16_t sync_seq)
{
    static BlOtaPkt_t pkt;
    bool in_session = false;
    uint32_t expected_size = 0UL;
    uint32_t expected_crc32 = 0UL;
    uint32_t expected_offset = 0UL;

    if (already_synced) {
        BL_SendReply(OTA_PKT_ACK, sync_seq, OTA_ERR_OK);
    }

    while (1) {
        BL_KickWatchdog();
        if (!BL_RecvPacket(&pkt, 2000U)) {
            continue;
        }

        if (pkt.type == OTA_PKT_SYNC) {
            if ((pkt.len == 4U) && (OTA_ReadU32LE(pkt.payload) == OTA_SYNC_MAGIC)) {
                in_session = false;
                expected_offset = 0UL;
                BL_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
            } else {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
            }
        } else if (pkt.type == OTA_PKT_BEGIN) {
            if (pkt.len != 8U) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }
            uint32_t img_size = OTA_ReadU32LE(&pkt.payload[0]);
            uint32_t img_crc  = OTA_ReadU32LE(&pkt.payload[4]);
            if ((img_size < 64UL) || (img_size > OTA_SLOT_A_MAX_SIZE) || ((img_size & 3UL) != 0UL)) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }

            BL_FlashDisableDCache();
            BL_FlashUnlock();
            bool ok = BL_FlashEraseSector(6U);
            if (ok && (img_size > (128UL * 1024UL))) {
                ok = BL_FlashEraseSector(7U);
            }
            BL_FlashLock();
            BL_FlashFlushAndEnableCaches();

            if (!ok) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_FLASH);
                continue;
            }

            expected_size = img_size;
            expected_crc32 = img_crc;
            expected_offset = 0UL;
            in_session = true;
            BL_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
        } else if (pkt.type == OTA_PKT_CHUNK) {
            if (!in_session) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
                continue;
            }
            if ((pkt.len < 8U) || (((pkt.len - 4U) & 3U) != 0U)) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }
            uint32_t offset = OTA_ReadU32LE(&pkt.payload[0]);
            uint32_t data_len = (uint32_t)(pkt.len - 4U);
            if ((offset > expected_size) || (data_len > (expected_size - offset))) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_BOUNDS);
                continue;
            }

            /* Idempotent retry handling if previous ACK was lost */
            if ((offset + data_len) == expected_offset) {
                const uint8_t *flash_ptr = (const uint8_t *)(OTA_SLOT_B_ADDR + offset);
                bool match = true;
                for (uint32_t i = 0; i < data_len; i++) {
                    if (flash_ptr[i] != pkt.payload[4U + i]) {
                        match = false;
                        break;
                    }
                }
                BL_SendReply(match ? OTA_PKT_ACK : OTA_PKT_NACK, pkt.seq, match ? OTA_ERR_OK : OTA_ERR_SEQ);
                continue;
            }

            if (offset != expected_offset) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_SEQ);
                continue;
            }

            /* Early vector table check on chunk 0 */
            if (offset == 0UL) {
                uint32_t msp = OTA_ReadU32LE(&pkt.payload[4]);
                uint32_t rst = OTA_ReadU32LE(&pkt.payload[8]);
                if (!OTA_ValidateVectors(msp, rst)) {
                    BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_VECTOR);
                    continue;
                }
            }

            BL_FlashDisableDCache();
            BL_FlashUnlock();
            bool ok = true;
            for (uint32_t i = 0; i < data_len; i += 4U) {
                uint32_t word = OTA_ReadU32LE(&pkt.payload[4U + i]);
                if (!BL_FlashProgramWord(OTA_SLOT_B_ADDR + offset + i, word)) {
                    ok = false;
                    break;
                }
            }
            BL_FlashLock();
            BL_FlashFlushAndEnableCaches();

            if (!ok) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_FLASH);
                continue;
            }

            expected_offset += data_len;
            BL_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
        } else if (pkt.type == OTA_PKT_COMMIT) {
            if (!in_session || (expected_offset != expected_size)) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
                continue;
            }

            BL_FlashFlushAndEnableCaches();
            uint32_t msp = *(const volatile uint32_t *)(OTA_SLOT_B_ADDR + 0UL);
            uint32_t rst = *(const volatile uint32_t *)(OTA_SLOT_B_ADDR + 4UL);
            if (!OTA_ValidateVectors(msp, rst)) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_VECTOR);
                in_session = false;
                continue;
            }

            uint32_t actual_crc = OTA_CRC32((const uint8_t *)OTA_SLOT_B_ADDR, expected_size);
            if (actual_crc != expected_crc32) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_CRC);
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
            if (!BL_WriteMeta(&meta)) {
                BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_FLASH);
                in_session = false;
                continue;
            }

            BL_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
            BL_DelayMs(30U);
            return; /* Return to main() to copy Slot B -> Slot A and boot */
        } else if (pkt.type == OTA_PKT_ABORT) {
            in_session = false;
            expected_offset = 0UL;
            BL_SendReply(OTA_PKT_ACK, pkt.seq, OTA_ERR_OK);
        } else {
            BL_SendReply(OTA_PKT_NACK, pkt.seq, OTA_ERR_STATE);
        }
    }
}

/* ==========================================================================
 * SLOT B -> SLOT A INSTALL & CLEAN JUMP TO SLOT A
 * ========================================================================== */
static bool BL_InstallPendingSlotB(const OtaMeta_t *meta)
{
    uint32_t img_size = meta->image_size;
    if ((img_size < 64UL) || (img_size > OTA_SLOT_A_MAX_SIZE) || ((img_size & 3UL) != 0UL)) {
        return false;
    }

    BL_FlashFlushAndEnableCaches();
    uint32_t b_msp = *(const volatile uint32_t *)(OTA_SLOT_B_ADDR + 0UL);
    uint32_t b_rst = *(const volatile uint32_t *)(OTA_SLOT_B_ADDR + 4UL);
    if (!OTA_ValidateVectors(b_msp, b_rst)) {
        return false;
    }

    if (OTA_CRC32((const uint8_t *)OTA_SLOT_B_ADDR, img_size) != meta->image_crc32) {
        return false;
    }

    BL_FlashDisableDCache();
    BL_FlashUnlock();
    bool ok = true;
    for (uint8_t sec = OTA_SLOT_A_FIRST_SECTOR; sec <= OTA_SLOT_A_LAST_SECTOR; sec++) {
        if (!BL_FlashEraseSector(sec)) {
            ok = false;
            break;
        }
    }

    if (ok) {
        for (uint32_t off = 0UL; off < img_size; off += 4UL) {
            uint32_t word = *(const volatile uint32_t *)(OTA_SLOT_B_ADDR + off);
            if (!BL_FlashProgramWord(OTA_SLOT_A_ADDR + off, word)) {
                ok = false;
                break;
            }
            if ((off & 0x3FFUL) == 0UL) {
                BL_KickWatchdog();
            }
        }
    }
    BL_FlashLock();
    BL_FlashFlushAndEnableCaches();

    if (!ok) {
        return false;
    }

    if (OTA_CRC32((const uint8_t *)OTA_SLOT_A_ADDR, img_size) != meta->image_crc32) {
        return false;
    }

    OtaMeta_t trial = *meta;
    trial.state = OTA_STATE_TRIAL;
    trial.boot_attempts = OTA_DEFAULT_TRIAL_BOOTS;
    return BL_WriteMeta(&trial);
}

static void BL_JumpToSlotA(void)
{
    uint32_t app_msp = *(const volatile uint32_t *)(OTA_SLOT_A_ADDR + 0UL);
    uint32_t app_rst = *(const volatile uint32_t *)(OTA_SLOT_A_ADDR + 4UL);

    __disable_irq();

    /* 1. Stop SysTick cleanly */
    SysTick->CTRL = 0UL;
    SysTick->LOAD = 0UL;
    SysTick->VAL  = 0UL;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;

    /* 2. Disable & reset USART1 and GPIOA */
    while ((USART1->SR & USART_SR_TC) == 0U) {
    }
    USART1->CR1 = 0UL;
    RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_GPIOARST;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_GPIOARST;
    RCC->APB2ENR &= ~RCC_APB2ENR_USART1EN;
    RCC->AHB1ENR &= ~RCC_AHB1ENR_GPIOAEN;

    /* 3. Reset RCC back to pristine 16 MHz HSI state so Slot A HAL_RCC_OscConfig starts clean */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != 0U) {
    }
    RCC->CFGR = 0UL;
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_CSSON | RCC_CR_HSEON);
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {
    }
    RCC->CR &= ~RCC_CR_HSEBYP;
    RCC->PLLCFGR = 0x24003010UL;
    RCC->CIR = 0UL;
    FLASH->ACR = FLASH_ACR_LATENCY_0WS;

    /* 4. Clear all NVIC enables and pending flags */
    for (uint32_t i = 0U; i < 8U; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }

    /* 5. Relocate VTOR, pin app_msp & app_rst in registers before updating MSP, and branch */
    SCB->VTOR = OTA_SLOT_A_ADDR;
    __DSB();
    __ISB();
#if defined(__arm__) || defined(__thumb__)
    __asm volatile (
        "msr msp, %0\n"
        "cpsie i\n"
        "bx %1\n"
        :
        : "r"(app_msp), "r"(app_rst)
        : "memory"
    );
#else
    __set_MSP(app_msp);
    __enable_irq();
    void (*app_entry)(void) = (void (*)(void))(uintptr_t)app_rst;
    app_entry();
#endif
    while (1) {
    }
}

int main(void)
{
    BL_ClockInit();
    BL_UartInit();

    /* Step 1: Full 300 ms startup window listening for OTA_PKT_SYNC on USART1
     * (loops across remaining window so stray Wi-Fi bridge noise cannot abort early) */
    {
        static BlOtaPkt_t sync_pkt;
        uint32_t win_start = g_ms_ticks;
        while ((g_ms_ticks - win_start) < 300U) {
            uint32_t rem = 300U - (g_ms_ticks - win_start);
            if (BL_RecvPacket(&sync_pkt, rem) &&
                (sync_pkt.type == OTA_PKT_SYNC) &&
                (sync_pkt.len == 4U) &&
                (OTA_ReadU32LE(sync_pkt.payload) == OTA_SYNC_MAGIC)) {
                BL_RunRescueMode(true, sync_pkt.seq);
                break;
            }
        }
    }

    while (1) {
        /* Step 2: Inspect Sector 1 OTA metadata */
        OtaMeta_t meta;
        const volatile uint8_t *meta_flash = (const volatile uint8_t *)OTA_META_ADDR;
        uint8_t *meta_dst = (uint8_t *)&meta;
        for (size_t i = 0; i < sizeof(OtaMeta_t); i++) {
            meta_dst[i] = meta_flash[i];
        }

        bool start_trial_iwdg = false;
        if (OTA_MetaIsValid(&meta)) {
            if (meta.state == OTA_STATE_PENDING) {
                if (!BL_InstallPendingSlotB(&meta)) {
                    BL_RunRescueMode(false, 0U);
                    continue;
                }
                /* Re-read updated TRIAL metadata so boot_attempts decrements on this first trial */
                for (size_t i = 0; i < sizeof(OtaMeta_t); i++) {
                    meta_dst[i] = meta_flash[i];
                }
            }

            if (OTA_MetaIsValid(&meta) && (meta.state == OTA_STATE_TRIAL)) {
                if (meta.boot_attempts == 0UL) {
                    /* New firmware failed all 3 trial boots -> stay in UART Rescue Mode */
                    BL_RunRescueMode(false, 0U);
                    continue;
                }
                meta.boot_attempts--;
                (void)BL_WriteMeta(&meta);
                start_trial_iwdg = true;
            }
        }

        /* Step 3: Validate Slot A vectors before jumping */
        uint32_t app_msp = *(const volatile uint32_t *)(OTA_SLOT_A_ADDR + 0UL);
        uint32_t app_rst = *(const volatile uint32_t *)(OTA_SLOT_A_ADDR + 4UL);
        if (!OTA_ValidateVectors(app_msp, app_rst)) {
            BL_RunRescueMode(false, 0U);
            continue;
        }

        if (start_trial_iwdg) {
            BL_StartTrialWatchdog();
        }
        BL_JumpToSlotA();
    }
}
