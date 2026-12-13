#include "AxelFlow_Serial.h"
/*
 * Mainly takes the instruction packet as a structure, converts it into array,
 * and sends it to Serial Bus Servo via Half Duplex UART,
 * then receives the data as a array, then it converts the received data into structure
 * and returns it. This is so that the main code AxelFlow.c works only on structures, and 
 * to isolate the UART code for Microcontroller cross compabilities.
 */
// TODO Communication via Pointers
//#define DEBUG_PRINT_COMMUNICATION
uint8_t info_array[INSTRUCTION_FRAME_BUFFER];

UART_HandleTypeDef AxelFlow_UART_Init(USART_TypeDef *UART_ID,
		uint32_t baud_rate)
{
	UART_HandleTypeDef huartx = {0};
	huartx.Instance = UART_ID;
	huartx.Init.BaudRate = baud_rate;
	huartx.Init.WordLength = UART_WORDLENGTH_8B;
	huartx.Init.StopBits = UART_STOPBITS_1;
	huartx.Init.Parity = UART_PARITY_NONE;
	huartx.Init.Mode = UART_MODE_TX_RX;
	huartx.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huartx.Init.OverSampling = UART_OVERSAMPLING_16;
//	huartx.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
//	huartx.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	HAL_HalfDuplex_Init(&huartx);
	return huartx;
}

uint8_t getChecksum(Instruction_Packet packet)
{
	uint8_t sum = packet.Packet_ID + packet.Length + packet.Instruction;

	for (uint8_t i = 0; i < packet.Length - 2; i++)
	{
		sum += packet.Param[i];
	}
	return ~sum;
}

void struct_to_arr(Instruction_Packet packet)
{
	info_array[0] = HEADER;
	info_array[1] = HEADER;
	info_array[2] = packet.Packet_ID;
	info_array[3] = packet.Length;
	info_array[4] = packet.Instruction;

	for (uint8_t i = 5; i < packet.Length + 3; i++)
		info_array[i] = packet.Param[i - 5];

	info_array[packet.Length + 3] = getChecksum(packet);

	for (uint8_t i = packet.Length + 4; i < INSTRUCTION_FRAME_BUFFER; i++)
	{
		info_array[i] = 0;
	}
}

Status_Packet arr_to_struct(uint8_t array[])
{
	static uint8_t prm[STATUS_FRAME_BUFFER];
	Status_Packet packet;
	packet.Header_1 = array[0];
	packet.Header_2 = array[1];
	packet.Packet_ID = array[2];
	packet.Length = array[3];
	packet.Error = array[4];
	uint8_t param_len = (packet.Length >= 2) ? (uint8_t)(packet.Length - 2) : 0;
	if (param_len > STATUS_FRAME_BUFFER)
		param_len = STATUS_FRAME_BUFFER;
	for (uint8_t i = 0; i < param_len; i++)
	{
		prm[i] = array[5 + i];
	}
	packet.Param = prm;
	packet.Checksum = (packet.Length >= 2 && (packet.Length + 3) < STATUS_FRAME_BUFFER)
			? array[packet.Length + 3] : 0;

	return packet;
}

Status_Packet AxelFlow_fire(UART_HandleTypeDef *huart, Instruction_Packet ip)
{
	HAL_StatusTypeDef err1, err2;
#ifndef DEBUG_PRINT_COMMUNICATION
	(void) err1, (void) err2; // silence warnings
#endif
	uint8_t Status_array[STATUS_FRAME_BUFFER];
	memset(Status_array, 0, STATUS_FRAME_BUFFER);
	struct_to_arr(ip);

	UART_HandleTypeDef huartx = *huart;
	huartx.gState = HAL_UART_STATE_READY;
	huartx.RxState = HAL_UART_STATE_READY;

	__HAL_UART_DISABLE_IT(&huartx, UART_IT_RXNE);
	SET_BIT(huartx.Instance->CR1, USART_CR1_TE | USART_CR1_RE);
	(void)huartx.Instance->SR;
	(void)huartx.Instance->DR;

	uint8_t tx_len = (uint8_t)(ip.Length + 4U);
	uint32_t tx_start = HAL_GetTick();
	err1 = HAL_OK;
	for (uint8_t i = 0; i < tx_len; i++)
	{
		while (!__HAL_UART_GET_FLAG(&huartx, UART_FLAG_TXE))
		{
			if (__HAL_UART_GET_FLAG(&huartx, UART_FLAG_RXNE))
			{
				(void)huartx.Instance->DR;
			}
			if ((HAL_GetTick() - tx_start) >= 50U)
			{
				err1 = HAL_TIMEOUT;
				break;
			}
		}
		if (err1 != HAL_OK)
		{
			break;
		}
		huartx.Instance->DR = info_array[i];
	}
	if (err1 == HAL_OK)
	{
		while (!__HAL_UART_GET_FLAG(&huartx, UART_FLAG_TC))
		{
			if (__HAL_UART_GET_FLAG(&huartx, UART_FLAG_RXNE))
			{
				(void)huartx.Instance->DR;
			}
			if ((HAL_GetTick() - tx_start) >= 50U)
			{
				err1 = HAL_TIMEOUT;
				break;
			}
		}
	}
	(void)huartx.Instance->SR;
	if (__HAL_UART_GET_FLAG(&huartx, UART_FLAG_RXNE))
	{
		(void)huartx.Instance->DR;
	}
	if (err1 != HAL_OK)
	{
		Status_Packet empty = {0};
		empty.Error = 0xFF;
		return empty;
	}

	uint32_t tickstart = HAL_GetTick();
	uint8_t rx_count = 0;
	uint8_t expected_end = STATUS_FRAME_BUFFER;
	while (rx_count < expected_end)
	{
		if (__HAL_UART_GET_FLAG(&huartx, UART_FLAG_RXNE))
		{
			Status_array[rx_count++] = (uint8_t)(huartx.Instance->DR & 0xFFU);
			if (rx_count >= 4)
			{
				for (uint8_t i = 0; i + 3 < rx_count; i++)
				{
					if (Status_array[i] == 0xFF && Status_array[i + 1] == 0xFF
							&& Status_array[i + 2] != 0xFF && Status_array[i + 3] >= 2)
					{
						uint16_t end_idx = (uint16_t)i + Status_array[i + 3] + 4U;
						if (end_idx <= STATUS_FRAME_BUFFER)
							expected_end = (uint8_t)end_idx;
						break;
					}
				}
			}
		}
		else if ((HAL_GetTick() - tickstart) >= STATUS_PACKET_TIMEOUT)
		{
			break;
		}
	}
	err2 = (rx_count > 0) ? HAL_OK : HAL_TIMEOUT;

	uint8_t Start_Index = 0;
	uint8_t found_header = 0;
	for (uint8_t i = 0; i < STATUS_FRAME_BUFFER - 3; i++)
	{
		if (Status_array[i] == 0xFF && Status_array[i + 1] == 0xFF
				&& Status_array[i + 2] != 0xFF && Status_array[i + 3] >= 2)
		{
			Start_Index = i;
			found_header = 1;
			break;
		}
	}

	if (!found_header || Status_array[Start_Index + 3] < 2
			|| (Start_Index + Status_array[Start_Index + 3] + 4) > STATUS_FRAME_BUFFER)
	{
		Status_Packet empty = {0};
		empty.Error = 0xFF;
		return empty;
	}

	uint8_t pkt_len = Status_array[Start_Index + 3] + 4;
	uint8_t Status_array_filtered[STATUS_FRAME_BUFFER];
	memset(Status_array_filtered, 0, sizeof(Status_array_filtered));

	for (uint8_t i = 0; i < pkt_len; i++)
	{
		Status_array_filtered[i] = Status_array[Start_Index + i];
	}
	Status_Packet packet = arr_to_struct(Status_array_filtered);
	HAL_Delay(1);
#ifdef DEBUG_PRINT_COMMUNICATION
	if (err1 != HAL_OK || (err2 != HAL_OK && err2 != HAL_TIMEOUT))
	{
		char temp[10];
		AxelFlow_debug_println("Communication Failed :(");
		sprintf(temp, "err1: %u", err1);
		AxelFlow_debug_println(temp);
		sprintf(temp, "err2: %u", err2);
		AxelFlow_debug_println(temp);
	}
#endif
	return packet;
}
