/**
  ******************************************************************************
  * @file           : ota_receiver.h
  * @brief          : Application-side OTA confirmation and blocking USART1
  *                   staging session (writes Slot B + Sector 1 PENDING meta).
  ******************************************************************************
  */

#ifndef INC_OTA_RECEIVER_H_
#define INC_OTA_RECEIVER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "ota_proto.h"

/* Called once after boot health check (imu_heading_ready): promotes TRIAL -> CONFIRMED */
void OTA_ConfirmCurrentImage(void);

/* Called from main_task on "OTA,1" when disarmed: stages firmware into Slot B and reboots */
void OTA_RunBlockingSession(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_OTA_RECEIVER_H_ */
