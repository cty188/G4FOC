/*
 * Usercan.c
 * 自定义FDCAN收发接口，将通用的测试与收发函数与应用逻辑解耦。
 */

#include "Usercan.h"
#include "fdcan.h"      // 引入 hfdcan1 句柄
#include <stdio.h>
#include <string.h>

#include "BspDriver.h"
#include "usart.h"      // 直接使用 huart1 发送调试信息
// 可根据需要扩展：发送事件、统计计数等
static volatile uint32_t g_can_rx_count = 0;
static volatile uint32_t g_can_tx_count = 0;

// 简易工具：串口打印一帧 CAN 数据
static void usercan_uart_print_frame(const char* tag, uint32_t id, uint8_t len, const uint8_t* data)
{
	char buf[128];
	int n = snprintf(buf, sizeof(buf), "CAN %s ID:%03lX Len:%u Data:", tag, (unsigned long)id, (unsigned)len);
	for (uint8_t i = 0; i < len && n < (int)sizeof(buf) - 4; i++)
	{
		int m = snprintf(&buf[n], sizeof(buf) - n, " %02X", data[i]);
		if (m < 0) break;
		n += m;
	}
	if (n < (int)sizeof(buf) - 2)
	{
		buf[n++] = '\r';
		buf[n++] = '\n';
	}
	HAL_UART_Transmit(&huart1, (uint8_t*)buf, (uint16_t)n, 100);
}

// DLC -> 数据长度(经典 CAN 0..8)
static uint8_t usercan_dlc_to_len(uint32_t dlc)
{
	switch (dlc)
	{
		case FDCAN_DLC_BYTES_0: return 0;
		case FDCAN_DLC_BYTES_1: return 1;
		case FDCAN_DLC_BYTES_2: return 2;
		case FDCAN_DLC_BYTES_3: return 3;
		case FDCAN_DLC_BYTES_4: return 4;
		case FDCAN_DLC_BYTES_5: return 5;
		case FDCAN_DLC_BYTES_6: return 6;
		case FDCAN_DLC_BYTES_7: return 7;
		case FDCAN_DLC_BYTES_8: return 8;
		default: return 8;
	}
}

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
		return -2;
	}
	g_can_tx_count++;
	return 0;
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
	/* Converts a float to an unsigned int, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}
void UserCAN_SendPosition(uint16_t id, float pos_rad, float vel_rad_s)
{
	uint8_t data[8] = {0};
	int u16 = float_to_uint(-pos_rad, -12.5f, 12.5f, 16);
	int v16 = float_to_uint(-vel_rad_s, -30.0f, 30.0f, 12);
	// 高字节放第2字节，低字节放第3字节（字节索引从0开始）
	data[1] = (uint8_t)((u16 >> 8) & 0xFF);
	data[2] = (uint8_t)(u16 & 0xFF);
	data[3] = (uint8_t)((v16 >> 4) & 0xFF);
	data[4] = (uint8_t)((v16 << 4)& 0xF0);
	UserCAN_SendStd(id, data, 8);
}

// 接收回调：打印ID和数据（与之前 main.c 中的逻辑移植）
extern float uq_output;
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
	{
		FDCAN_RxHeaderTypeDef rxHeader;
		uint8_t rxData[64];
		if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK)
		{
//		uint8_t rx_len = usercan_dlc_to_len(rxHeader.DataLength);
//		// 串口打印 RX 帧
//		usercan_uart_print_frame("RX", rxHeader.Identifier, rx_len, rxData);

			// 仅当ID与本机ID一致，且长度为8字节时，进行使能检测与数据解包，并喂狗更新 lastRecvTime
			if ((rxHeader.DataLength == FDCAN_DLC_BYTES_8) && (rxHeader.Identifier == LOCAL_CAN_ID))
			{
				// 检查是否为“使能包”：data[0..6]=0xFF, data[7]=0xFC
				if (rxData[0]==0xFF && rxData[1]==0xFF && rxData[2]==0xFF && rxData[3]==0xFF &&
				    rxData[4]==0xFF && rxData[5]==0xFF && rxData[6]==0xFF && rxData[7]==0xFC)
				{
					motor_enabled = 1;
                    const char* msg = "ENABLE by CAN\r\n";
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, (uint16_t)strlen(msg), 100);
				}
				// 失能包：data[0..6]=0xFF, data[7]=0xFD （可选）
				if (rxData[0]==0xFF && rxData[1]==0xFF && rxData[2]==0xFF && rxData[3]==0xFF &&
				    rxData[4]==0xFF && rxData[5]==0xFF && rxData[6]==0xFF && rxData[7]==0xFD)
				{
					motor_enabled = 0;
                    const char* msg = "DISABLE by CAN\r\n";
                    HAL_UART_Transmit(&huart1, (uint8_t*)msg, (uint16_t)strlen(msg), 100);
				}
				// 喂狗：记录最新接收时间
				lastRecvTime = HAL_GetTick();

//				// 解12位两补码定点数 -> 映射到[-10,10]
				if(rxData[6]!=0xFF && (rxData[7]!=0xFD||rxData[7]==0xFC))
				{
					uint16_t raw12 = ((uint16_t)(rxData[6] & 0x0F) << 8) | rxData[7];
					float value = uint_to_float(raw12, -10.0f, 10.0f, 12);
					uq_output = value;
					char line[64];
					int n = snprintf(line, sizeof(line), "AMP:%.3f (raw12:%u)\r\n", value, (unsigned)raw12);
					if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t*)line, (uint16_t)n, 100);
				}
			}
		}
	}
}

