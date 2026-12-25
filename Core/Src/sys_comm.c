/**
  ******************************************************************************
  * @file           : sys_comm.c
  * @brief          : System DWT microsecond timer, UART/USB CDC printf (_write)
  *                   redirection, and UART RX interrupt callback.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "sys_comm.h"
#include "task_handler.h"

/* --- Transport & UART RX State --- */
volatile bool use_usb_logging = false;        /* Route logs/telem to USB CDC vs USART1 | W: main_task (usb) | R: _write, SysComm_SendRaw */
static SemaphoreHandle_t xUartTxMutex = NULL; /* Serializes USART1 TX across tasks & OTA | W: SysComm_Init | R: _write, SysComm_SendRaw, SysComm_Acquire/Release */
uint8_t rx_data;                              /* 1-byte UART RX IT target | W: HAL_UART_Receive_IT | R: HAL_UART_RxCpltCallback */
static char rx_buffer[32];                    /* Line accumulator for USART1 RX ISR | W: HAL_UART_RxCpltCallback | R: HAL_UART_RxCpltCallback */
uint8_t rx_index = 0;                         /* Current UART RX line length | W: HAL_UART_RxCpltCallback, ota_receiver.c | R: HAL_UART_RxCpltCallback */

/* Functions -----------------------------------------------------------------*/

void SysComm_Init(void) {
    if (xUartTxMutex == NULL) {
        xUartTxMutex = xSemaphoreCreateMutex();
    }
}

int _write(int file, char *ptr, int len) {
    (void)file;
    // 1. Generate the timestamp header string
    char header[32];
    int h_len = snprintf(header, sizeof(header), "[%lu us] ", (unsigned long)get_us());

    // 2. Combine header and message into a single buffer to prevent interleaving
    #define MAX_LOG_LEN 256
    char combined[MAX_LOG_LEN];

    // Truncate payload if it exceeds the local buffer size
    int payload_len = (len < (int)(MAX_LOG_LEN - h_len - 1)) ? len : (int)(MAX_LOG_LEN - h_len - 1);

    memcpy(combined, header, h_len);
    memcpy(combined + h_len, ptr, payload_len);
    int total_len = h_len + payload_len;

    if (use_usb_logging) {
        // --- USB CDC Logging ---
        uint8_t status = USBD_BUSY;
        uint8_t retries = 0;

        do {
            status = CDC_Transmit_FS((uint8_t *)combined, total_len);
            if (status == USBD_BUSY) {
                vTaskDelay(pdMS_TO_TICKS(1)); // Yield to other tasks
                retries++;
            }
        } while (status == USBD_BUSY && retries < 10); // 10ms timeout

    } else {
        // --- Thread-safe UART TX (prevents TxXferCount underflow / stack dump on concurrent printf) ---
        bool use_mutex = (xUartTxMutex != NULL) &&
                         (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) &&
                         (__get_IPSR() == 0U);
        if (use_mutex) {
            if (xSemaphoreTake(xUartTxMutex, pdMS_TO_TICKS(25)) != pdTRUE) {
                return len; /* Drop cleanly on contention instead of clobbering huart1 */
            }
        }

        HAL_UART_Transmit(&huart1, (uint8_t *)combined, (uint16_t)total_len, 20);

        if (use_mutex) {
            xSemaphoreGive(xUartTxMutex);
        }
    }
    return len; // Return original length so standard library tracking stays accurate
}

HAL_StatusTypeDef SysComm_SendRaw(const uint8_t *data, uint16_t len) {
    if ((data == NULL) || (len == 0U)) {
        return HAL_ERROR;
    }

    if (use_usb_logging) {
        for (uint8_t retries = 0U; retries < 5U; retries++) {
            uint8_t status = CDC_Transmit_FS((uint8_t *)data, len);
            if (status == USBD_OK) {
                return HAL_OK;
            }
            if (status != USBD_BUSY) {
                return HAL_ERROR;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        return HAL_BUSY;
    }

    bool use_mutex = (xUartTxMutex != NULL) &&
                     (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) &&
                     (__get_IPSR() == 0U);
    if (use_mutex) {
        if (xSemaphoreTake(xUartTxMutex, pdMS_TO_TICKS(5)) != pdTRUE) {
            return HAL_BUSY; /* Drop cleanly instead of blocking or buffering */
        }
    }

    HAL_StatusTypeDef st = HAL_UART_Transmit(&huart1, (uint8_t *)data, len, 10);

    if (use_mutex) {
        xSemaphoreGive(xUartTxMutex);
    }
    return st;
}

bool SysComm_AcquireUartExclusive(uint32_t timeout_ms) {
    if (xUartTxMutex == NULL) {
        return true;
    }
    return (xSemaphoreTake(xUartTxMutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
}

void SysComm_ReleaseUartExclusive(void) {
    if (xUartTxMutex != NULL) {
        xSemaphoreGive(xUartTxMutex);
    }
}

void DWT_Init(void) {
    // 1. Enable TRCENA (Trace Enable) in CoreDebug DEMCR register
    CoreDebug_DEMCR |= (1 << 24);

    // 2. Reset the cycle counter
    DWT_CYCCNT = 0;

    // 3. Enable the CYCCNT (Cycle Counter) bit in DWT Control register
    DWT_CTRL |= (1 << 0);
}

uint32_t get_us(void) {
    return (uint32_t)(DWT_CYCCNT / (SystemCoreClock / 1000000));
}

uint32_t Elapsed_us(uint32_t *last_us) {
    const uint32_t us_wrap_period = (uint32_t)(0xFFFFFFFFUL / (SystemCoreClock / 1000000UL)) + 1UL;
    uint32_t now_us = get_us();
    uint32_t dt_us = (now_us >= *last_us) ? (now_us - *last_us) : ((us_wrap_period - *last_us) + now_us);
    *last_us = now_us;
    return dt_us;
}

float Elapsed_dt_s(uint32_t *last_us, float default_dt, float min_dt, float max_dt) {
    uint32_t dt_us = Elapsed_us(last_us);
    if (dt_us == 0U) {
        return default_dt;
    }
    float dt = (float)dt_us * 1e-6f;
    if (dt < min_dt) return min_dt;
    if (dt > max_dt) return max_dt;
    return dt;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        // Check for end of line/command
        if (rx_data == '\n' || rx_data == '\r') {
            rx_buffer[rx_index] = '\0'; // Null-terminate the string

            if (rx_index > 0) {
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                // Send the received string to the queue
                xQueueSendFromISR(xUartRxQueue, rx_buffer, &xHigherPriorityTaskWoken);
                rx_index = 0;
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Force context switch if needed
            }
        } else {
            // Append byte to buffer if there's space (avoid overflow)
            if (rx_index < 31) {
                rx_buffer[rx_index++] = rx_data;
            }
        }
        // Re-arm the interrupt for the next byte rapidly
        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}

