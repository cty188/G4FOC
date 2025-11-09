/*
 * Usercan.c
 * 自定义FDCAN收发接口，将通用的测试与收发函数与应用逻辑解耦。
 */

#include "Usercan.h"
#include "fdcan.h"      // 引入 hfdcan1 句柄
#include <stdio.h>
#include <string.h>

// 可根据需要扩展：发送事件、统计计数等
static volatile uint32_t g_can_rx_count = 0;
static volatile uint32_t g_can_tx_count = 0;

// 内部工具：根据长度获取DLC枚举值（经典CAN最大8字节）
static uint32_t usercan_len_to_dlc(uint8_t len)
{
	switch(len)
	{
		case 0: return FDCAN_DLC_BYTES_0;
		case 1: return FDCAN_DLC_BYTES_1;
		case 2: return FDCAN_DLC_BYTES_2;
		case 3: return FDCAN_DLC_BYTES_3;
		case 4: return FDCAN_DLC_BYTES_4;
		case 5: return FDCAN_DLC_BYTES_5;
		case 6: return FDCAN_DLC_BYTES_6;
		case 7: return FDCAN_DLC_BYTES_7;
		default: return FDCAN_DLC_BYTES_8;
	}
}

// 发送固定测试字符串 "HelloCAN"
void CAN_Test_Send(void)
{
	const uint8_t txt[8] = { 'H','e','l','l','o','C','A','N' };
	UserCAN_SendStd(0x123, txt, 8);
}

// 通用发送函数：标准ID（11位），经典CAN，最大8字节
int UserCAN_SendStd(uint16_t id, const uint8_t* data, uint8_t len)
{
	if (len > 8) len = 8; // 截断保护
	if (data == NULL) return -1;

	FDCAN_TxHeaderTypeDef txHeader = {0};
	txHeader.Identifier = id & 0x7FF;
	txHeader.IdType = FDCAN_STANDARD_ID;
	txHeader.TxFrameType = FDCAN_DATA_FRAME;
	txHeader.DataLength = usercan_len_to_dlc(len);
	txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	txHeader.BitRateSwitch = FDCAN_BRS_OFF;
	txHeader.FDFormat = FDCAN_CLASSIC_CAN;
	txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	txHeader.MessageMarker = 0;

	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &txHeader, (uint8_t*)data) != HAL_OK)
	{
		printf("CAN TX enqueue failed\r\n");
		return -2;
	}
	g_can_tx_count++;
	return 0;
}

// 接收回调：打印ID和数据（与之前 main.c 中的逻辑移植）
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
	{
		FDCAN_RxHeaderTypeDef rxHeader;
		uint8_t rxData[64];
		if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK)
		{
			uint8_t len = 0;
			switch (rxHeader.DataLength)
			{
				case FDCAN_DLC_BYTES_0: len = 0; break;
				case FDCAN_DLC_BYTES_1: len = 1; break;
				case FDCAN_DLC_BYTES_2: len = 2; break;
				case FDCAN_DLC_BYTES_3: len = 3; break;
				case FDCAN_DLC_BYTES_4: len = 4; break;
				case FDCAN_DLC_BYTES_5: len = 5; break;
				case FDCAN_DLC_BYTES_6: len = 6; break;
				case FDCAN_DLC_BYTES_7: len = 7; break;
				case FDCAN_DLC_BYTES_8: len = 8; break;
				default: len = 8; break; // 经典CAN最大8字节
			}
			g_can_rx_count++;
			printf("CAN RX ID=0x%03lX LEN=%u DATA=", rxHeader.Identifier, (unsigned)len);
			for (uint8_t i = 0; i < len; i++)
			{
				printf("%c(0x%02X) ", (rxData[i] >= 32 && rxData[i] <= 126) ? rxData[i] : '.', rxData[i]);
			}
			printf("\r\n");
		}
	}
}

// 可选：提供获取统计计数的接口（如需要可在 .h 中声明）
uint32_t UserCAN_GetRxCount(void) { return g_can_rx_count; }
uint32_t UserCAN_GetTxCount(void) { return g_can_tx_count; }

