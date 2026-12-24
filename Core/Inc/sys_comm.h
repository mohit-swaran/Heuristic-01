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
void SysComm_Init(void);
int _write(int file, char *ptr, int len);
HAL_StatusTypeDef SysComm_SendRaw(const uint8_t *data, uint16_t len);
void DWT_Init(void);
uint32_t get_us(void);
uint32_t Elapsed_us(uint32_t *last_us);
float Elapsed_dt_s(uint32_t *last_us, float default_dt, float min_dt, float max_dt);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* INC_SYS_COMM_H_ */

