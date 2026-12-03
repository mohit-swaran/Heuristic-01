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

/* Variables -----------------------------------------------------------------*/
volatile bool use_usb_logging = false;
// UART RX Variables
uint8_t rx_data;
char rx_buffer[32];
uint8_t rx_index = 0;

/* Functions -----------------------------------------------------------------*/

//int _write(int file, char *ptr, int len) {
//    // Use blocking UART transmission with a timeout (e.g., 10ms or HAL_MAX_DELAY)
//    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, (uint16_t)len, 10);
//    return len;
//}
int _write(int file, char *ptr, int len) {
    // 1. Generate the timestamp header string
    char header[32];
    int h_len = snprintf(header, sizeof(header), "[%lu us] ", get_us());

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
        // --- UART DMA Logging Fix ---
        // Forcefully clear a stuck busy state caused by an electrical glitch/timeout
        if (huart1.gState == HAL_UART_STATE_BUSY_TX) {
            huart1.gState = HAL_UART_STATE_READY;
            __HAL_UNLOCK(&huart1);
        }

        HAL_UART_Transmit(&huart1, (uint8_t *)combined, (uint16_t)total_len, 10);
    }
    return len; // Return original length so standard library tracking stays accurate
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

