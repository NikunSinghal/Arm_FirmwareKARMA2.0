#include "AxelFlow_Debug.h"
#include "usbd_cdc_if.h"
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
    if (CDC_Transmit_FS((uint8_t *)str, strlen(str)) == USBD_OK)
        return HAL_OK;

    return HAL_BUSY;
}

HAL_StatusTypeDef AxelFlow_debug_println(char *st)
{
    char str[200];
    int len = snprintf(str, sizeof(str), "%s\r\n", st);

    if (len < 0 || len >= sizeof(str))
        return HAL_ERROR;

    if (CDC_Transmit_FS((uint8_t *)str, len) == USBD_OK)
        return HAL_OK;

    return HAL_BUSY;
}
