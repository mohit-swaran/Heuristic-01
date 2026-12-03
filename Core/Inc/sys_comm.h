/**
  ******************************************************************************
  * @file           : sys_comm.h
  * @brief          : Header for sys_comm.c - System DWT microsecond timer,
  *                   UART/USB CDC printf (_write) redirection, and UART RX ISR.
  ******************************************************************************
  */

#ifndef INC_SYS_COMM_H_
#define INC_SYS_COMM_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "robot_config.h"
#include "usbd_cdc_if.h"

/* Exported Variables --------------------------------------------------------*/
extern volatile bool use_usb_logging;
extern uint8_t       rx_data;
extern char          rx_buffer[32];
extern uint8_t       rx_index;

/* Exported Function Prototypes ----------------------------------------------*/
int _write(int file, char *ptr, int len);
void DWT_Init(void);
uint32_t get_us(void);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* INC_SYS_COMM_H_ */

