/**
  ******************************************************************************
  * @file    can_bridge.c
  * @brief   Modular CAN1 ASCII transport bridge using 29-bit Extended CAN IDs.
  ******************************************************************************
  */

#include "can_bridge.h"
#include "main.h"
#include <string.h>

#if USE_CAN_TRANSPORT

static CAN_HandleTypeDef *s_hcan = NULL;
static char s_rx_line[CAN_RX_BUFFER_SIZE];
static uint32_t s_rx_idx = 0U;

static char s_rx_queue[CAN_RX_QUEUE_SIZE][CAN_RX_BUFFER_SIZE];
static volatile uint8_t s_q_head = 0U;
static volatile uint8_t s_q_tail = 0U;
static volatile uint8_t s_q_count = 0U;

/**
  * @brief  Configure bxCAN filter bank 0 for exact 29-bit Extended RX ID match,
  *         start CAN1, and enable FIFO0 message-pending interrupt.
  * @param  hcan_handle Pointer to initialized CAN_HandleTypeDef.
  */
void CAN_Bridge_Init(CAN_HandleTypeDef *hcan_handle)
{
    CAN_FilterTypeDef sFilterConfig = {0};

    s_hcan = hcan_handle;
    s_rx_idx = 0U;
    s_q_head = 0U;
    s_q_tail = 0U;
    s_q_count = 0U;

    /* 32-bit ID/Mask filter register layout: [31:3]=ExtId[28:0], [2]=IDE, [1]=RTR */
    uint32_t filter_id   = (CAN_RX_EXT_ID << 3U) | CAN_ID_EXT | CAN_RTR_DATA;
    uint32_t filter_mask = (0x1FFFFFFFUL << 3U) | CAN_ID_EXT | CAN_RTR_REMOTE;

    sFilterConfig.FilterBank           = 0U;
    sFilterConfig.FilterMode           = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale          = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh         = (uint16_t)(filter_id >> 16U);
    sFilterConfig.FilterIdLow          = (uint16_t)(filter_id & 0xFFFFU);
    sFilterConfig.FilterMaskIdHigh     = (uint16_t)(filter_mask >> 16U);
    sFilterConfig.FilterMaskIdLow      = (uint16_t)(filter_mask & 0xFFFFU);
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    sFilterConfig.FilterActivation     = CAN_FILTER_ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(s_hcan, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_CAN_Start(s_hcan) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_CAN_ActivateNotification(s_hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief  Chunk an outgoing ASCII string into <=8-byte Extended CAN frames
  *         on CAN_TX_EXT_ID, waiting for a free TX mailbox before each frame.
  * @param  msg Null-terminated ASCII message string.
  */
void CAN_Bridge_Send(const char *msg)
{
    if (s_hcan == NULL || msg == NULL || msg[0] == '\0')
    {
        return;
    }

    size_t len = strlen(msg);
    size_t offset = 0U;

    CAN_TxHeaderTypeDef txHeader = {0};
    txHeader.ExtId = CAN_TX_EXT_ID;
    txHeader.StdId = 0U;
    txHeader.IDE   = CAN_ID_EXT;
    txHeader.RTR   = CAN_RTR_DATA;
    txHeader.TransmitGlobalTime = DISABLE;

    while (offset < len)
    {
        uint32_t chunk = (uint32_t)(len - offset);
        if (chunk > 8U)
        {
            chunk = 8U;
        }

        uint32_t start_tick = HAL_GetTick();
        while (HAL_CAN_GetTxMailboxesFreeLevel(s_hcan) == 0U)
        {
            if ((HAL_GetTick() - start_tick) > CAN_TX_TIMEOUT_MS)
            {
                return;
            }
        }

        uint8_t txData[8] = {0};
        memcpy(txData, &msg[offset], chunk);
        txHeader.DLC = chunk;

        uint32_t txMailbox = 0U;
        if (HAL_CAN_AddTxMessage(s_hcan, &txHeader, txData, &txMailbox) != HAL_OK)
        {
            return;
        }

        offset += chunk;
    }
}

/**
  * @brief  Pop one reassembled ASCII command line from the CAN RX queue.
  * @param  out_buf Destination buffer for null-terminated ASCII line.
  * @param  max_len Size of out_buf in bytes.
  * @retval 1 if a line was popped, 0 if the queue is empty.
  */
uint8_t CAN_Bridge_ReadLine(char *out_buf, uint32_t max_len)
{
    if (out_buf == NULL || max_len == 0U || s_q_count == 0U)
    {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_q_count == 0U)
    {
        __set_PRIMASK(primask);
        return 0U;
    }

    strncpy(out_buf, s_rx_queue[s_q_tail], max_len - 1U);
    out_buf[max_len - 1U] = '\0';
    s_q_tail = (uint8_t)((s_q_tail + 1U) % CAN_RX_QUEUE_SIZE);
    s_q_count--;
    __set_PRIMASK(primask);
    return 1U;
}

/**
  * @brief  HAL CAN FIFO0 RX callback: reassembles <=8-byte frames into
  *         completed ASCII command lines in the RX ring queue.
  * @param  hcan Pointer to CAN handle.
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK)
    {
        return;
    }

    if (rxHeader.IDE != CAN_ID_EXT || rxHeader.RTR != CAN_RTR_DATA || rxHeader.ExtId != CAN_RX_EXT_ID)
    {
        return;
    }

    uint32_t dlc = (rxHeader.DLC <= 8U) ? rxHeader.DLC : 8U;
    for (uint32_t i = 0U; i < dlc; i++)
    {
        uint8_t ch = rxData[i];
        if (ch == '\n' || ch == '\r')
        {
            if (s_rx_idx > 0U)
            {
                s_rx_line[s_rx_idx] = '\0';
                if (s_q_count < CAN_RX_QUEUE_SIZE)
                {
                    memcpy(s_rx_queue[s_q_head], s_rx_line, s_rx_idx + 1U);
                    s_q_head = (uint8_t)((s_q_head + 1U) % CAN_RX_QUEUE_SIZE);
                    s_q_count++;
                }
                s_rx_idx = 0U;
            }
        }
        else if (s_rx_idx < (CAN_RX_BUFFER_SIZE - 1U))
        {
            s_rx_line[s_rx_idx++] = (char)ch;
        }
    }
}

#else

void CAN_Bridge_Init(CAN_HandleTypeDef *hcan_handle)
{
    (void)hcan_handle;
}

void CAN_Bridge_Send(const char *msg)
{
    (void)msg;
}

uint8_t CAN_Bridge_ReadLine(char *out_buf, uint32_t max_len)
{
    (void)out_buf;
    (void)max_len;
    return 0U;
}

#endif /* USE_CAN_TRANSPORT */
