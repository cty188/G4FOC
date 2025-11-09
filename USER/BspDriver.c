#include "BspDriver.h"

#include "tim.h"
#include "usart.h"      // STM32 HAL库的UART头文件
#include "stdio.h"
#include "string.h"

#define VOLT_SUPPLY 12 //供电母线电压
#define MAX_VOLT 6.9f  //限制供电电压(平均值)，最高为VOLT_SUPPLY/√3; 4010电机:6.9V, 2804电机:4V

float targetVotage = 0;    //当前目标电压
uint8_t beepPlaying = 0;   //当前是否在蜂鸣状态
uint8_t motorID = 1;       //初始电机ID
uint8_t ledBlink = 1;      //led是否处于正常闪烁模式
float speed = 0;           //传感器作差数据所得转速
float filteredAngle = 0;   //经滤波得到的转子角度
uint32_t lastRecvTime = 0; //上次收到CAN数据帧的时间
Kalman angleFilter; //卡尔曼滤波结构体

void Kalman_Init(Kalman* p,float T_Q,float T_R)
{
	p->X_last = (float)0;
	p->P_last = 0;
	p->Q = T_Q;
	p->R = T_R;
	p->A = 1;
	p->H = 1;
	p->X_mid = p->X_last;
}

float Kalman_Filter(Kalman* p,float dat)
{
	if(!p) return 0;
	p->X_mid =p->A*p->X_last;                     //x(k|k-1) = AX(k-1|k-1)+BU(k)
	p->P_mid = p->A*p->P_last+p->Q;               //p(k|k-1) = Ap(k-1|k-1)A'+Q
	p->kg = p->P_mid/(p->P_mid+p->R);             //kg(k) = p(k|k-1)H'/(Hp(k|k-1)'+R)
	p->X_now = p->X_mid+p->kg*(dat-p->X_mid);     //x(k|k) = X(k|k-1)+kg(k)(Z(k)-HX(k|k-1))
	p->P_now = (1-p->kg)*p->P_mid;                //p(k|k) = (I-kg(k)H)P(k|k-1)
	p->P_last = p->P_now;
	p->X_last = p->X_now;
	return p->X_now;
}

void CAN_Init()
{
//	CAN_FilterTypeDef filter;
//	filter.FilterActivation = ENABLE;
//	filter.FilterMode = CAN_FILTERMODE_IDMASK;
//	filter.FilterMode = CAN_FILTERMODE_IDMASK;
//	filter.FilterScale = CAN_FILTERSCALE_32BIT;
//	filter.FilterIdHigh = 0x0000;
//	filter.FilterIdLow = 0x0000;
//	filter.FilterMaskIdHigh = 0x0000;
//	filter.FilterMaskIdLow = 0x0000;
//	filter.FilterBank = 0;
//	filter.FilterFIFOAssignment = CAN_RX_FIFO0;
//	HAL_CAN_ConfigFilter(&hcan, &filter);
//	HAL_CAN_Start(&hcan);
//	HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

//发送一个反馈数据帧
void CAN_SendState(float angle, float speed)
{
//	CAN_TxHeaderTypeDef header;
//	header.StdId = motorID + 0x100;
//	header.IDE = CAN_ID_STD;
//	header.RTR = CAN_RTR_DATA;
//	header.DLC = 8;
//	
//	uint8_t data[8];
//	memcpy(data,&(int32_t){angle*1000},4); //角度数据放在前四个字节
//	memcpy(&data[4],&(int16_t){speed*10},2); //转速数据放在第5-6字节
//	
//	uint32_t mailbox;
//	HAL_CAN_AddTxMessage(&hcan, &header, data, &mailbox);
}

//CAN收到数据的中断回调
void HAL_CAN_RxFifo0MsgPendingCallback(FDCAN_HandleTypeDef *hcan)
{
//	CAN_RxHeaderTypeDef header;
//	uint8_t rxData[8];
//	
//	if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, rxData) != HAL_OK)
//		return;
//	
//	if(header.StdId == 0x100 && motorID <= 4) //ID=1~4接收0x100数据帧
//	{
//		targetVotage = *(int16_t*)&rxData[(motorID-1)*2] / 1000.0f;
//		lastRecvTime = HAL_GetTick();
//	}
//	else if(header.StdId == 0x200 && motorID > 4) //ID=5~8接收0x200数据帧
//	{
//		targetVotage = *(int16_t*)&rxData[(motorID-5)*2] / 1000.0f;
//		lastRecvTime = HAL_GetTick();
//	}
}

void SimpleFOC_Init()
{
//	MagneticSensor_Init(); //初始化磁传感器
//	
	voltage_power_supply=VOLT_SUPPLY; //设定FOC所需参数
	voltage_limit=MAX_VOLT;
	voltage_sensor_align=2;
	targetVotage=0;
//	
	Motor_init(); //初始化电机信息
	Motor_initFOC(); //初始化FOC参数
//	
//	//motorID = Flash_ReadMotorID(); //从Flash读取电机ID
	motorID = motorID ? motorID : 1;
}

void Motor_SpeedCalcProcess()
{
	const uint8_t speedLpfLen = 5;
	static float speedLpfBuf[speedLpfLen] = {0}; //存放5个filteredAngle
	
	float angle = filteredAngle;
	float curSpeed = (angle-speedLpfBuf[0])*1000/speedLpfLen/_2PI*60;
	speed = curSpeed;
	
	for(uint8_t i=0; i<speedLpfLen-1; i++)
		speedLpfBuf[i] = speedLpfBuf[i+1];
	speedLpfBuf[speedLpfLen-1] = angle;
}

void uart_printf(int data)
{
	char temp[64];
	sprintf(temp, "%d\n", data);
	HAL_UART_Transmit(&huart1, (const unsigned char*)temp, strlen((const char*)temp), 1000);
}

// 打印三个浮点数，格式：数字1,数字2,数字3\n
void uart_printf2f(float f1, float f2)
{
	char temp[64];
	sprintf(temp, "%.3f,%.3f\n", f1, f2);
	HAL_UART_Transmit(&huart1, (const unsigned char*)temp, strlen((const char*)temp), 1000);
}

// 打印三个浮点数，格式：数字1,数字2,数字3\n
void uart_printf3f(float f1, float f2, float f3)
{
	char temp[64];
	sprintf(temp, "%.3f,%.3f,%.3f\n", f1, f2, f3);
	HAL_UART_Transmit(&huart1, (const unsigned char*)temp, strlen((const char*)temp), 1000);
}

void uart_printf6f(float f1, float f2, float f3,float f4, float f5, float f6)
{
	char temp[128];
	sprintf(temp, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", f1, f2, f3, f4, f5, f6);
	HAL_UART_Transmit(&huart1, (const unsigned char*)temp, strlen((const char*)temp), 1000);
}

