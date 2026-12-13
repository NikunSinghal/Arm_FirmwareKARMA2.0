#include "AxelFlow_Debug.h"
#include "can_bridge.h"
#if !USE_CAN_TRANSPORT
#include "usbd_cdc_if.h"
#endif
#include <string.h>
#include <stdio.h>

/* keep the variable to avoid linker / header mismatch */
UART_HandleTypeDef huartx;

void AxelFlow_debug_init(UART_HandleTypeDef *huart)
{
    /* UART no longer used, but keep API intact */
    (void)huart;
}

HAL_StatusTypeDef AxelFlow_debug_print(char *str)
{
#if USE_CAN_TRANSPORT
    if (str == NULL || str[0] == '\0')
        return HAL_OK;

    CAN_Bridge_Send(str);
    return HAL_OK;
#else
    if (CDC_Transmit_FS((uint8_t *)str, strlen(str)) == USBD_OK)
        return HAL_OK;

    return HAL_BUSY;
#endif
}

HAL_StatusTypeDef AxelFlow_debug_println(char *st)
{
#if USE_CAN_TRANSPORT
    if (st == NULL)
        return HAL_OK;

    char str[200];
    int len = snprintf(str, sizeof(str), "%s\r\n", st);

    if (len < 0 || len >= (int)sizeof(str))
        return HAL_ERROR;

    CAN_Bridge_Send(str);
    return HAL_OK;
#else
    char str[200];
    int len = snprintf(str, sizeof(str), "%s\r\n", st);

    if (len < 0 || len >= sizeof(str))
        return HAL_ERROR;

    if (CDC_Transmit_FS((uint8_t *)str, len) == USBD_OK)
        return HAL_OK;

    return HAL_BUSY;
#endif
}
