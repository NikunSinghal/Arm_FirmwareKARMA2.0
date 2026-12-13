/**
  ******************************************************************************
  * @file    can_bridge.h
  * @brief   Modular CAN1 ASCII transport bridge (29-bit Extended CAN IDs).
  ******************************************************************************
  */

#ifndef INC_CAN_BRIDGE_H_
#define INC_CAN_BRIDGE_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* ========================================================================== */
/*                        CAN TRANSPORT CONFIGURATION                         */
/* ========================================================================== */
/* Set to 1 to communicate over CAN1 (disables USB CDC); 0 to use USB CDC.    */
#define USE_CAN_TRANSPORT   1

/* Unique device ID on the shared CAN bus (0=Dynamixel Arm, 1=Stepper1, 2=Stepper2). */
#define MY_CAN_DEVICE_ID    0

/* Set to 0 for PA11 (CAN_RX) / PA12 (CAN_TX),                                */
/* or 1 for PB8 (CAN_RX) / PB9 (CAN_TX) AFIO remap.                           */
#define CAN_REMAP_PB8_PB9   1

/* 29-bit Extended CAN IDs (collision-free with NMotion 11-bit std frames)    */
#define CAN_EXT_ID_BASE     0x18D00000UL
#define CAN_RX_EXT_ID       (CAN_EXT_ID_BASE | ((uint32_t)(MY_CAN_DEVICE_ID) << 8) | 0x01UL)
#define CAN_TX_EXT_ID       (CAN_EXT_ID_BASE | ((uint32_t)(MY_CAN_DEVICE_ID) << 8) | 0x02UL)

#define CAN_RX_BUFFER_SIZE  128U
#define CAN_RX_QUEUE_SIZE   8U
#define CAN_TX_TIMEOUT_MS   50U

void CAN_Bridge_Init(CAN_HandleTypeDef *hcan_handle);
void CAN_Bridge_Send(const char *msg);
uint8_t CAN_Bridge_ReadLine(char *out_buf, uint32_t max_len);

#ifdef __cplusplus
}
#endif

#endif /* INC_CAN_BRIDGE_H_ */
