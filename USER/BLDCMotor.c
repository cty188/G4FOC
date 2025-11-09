
/************************************************
本文件主要来自CSDN博主loop222对SimpleFOC项目的移植
原教程：https://blog.csdn.net/loop222/article/details/120471390
本项目删除了部分代码，添加了Flash数据读取和对蜂鸣功能的兼容
************************************************/

// BLDCMotor.c
// 本文件实现了无刷直流电机（BLDC）FOC控制的主要流程，包括初始化、传感器校准、开环/闭环控制、电压输出等。
// 详细注释已添加，便于理解每一步的作用。


#include "BLDCmotor.h"         // BLDC电机相关头文件
#include "FOCMotor.h"          // FOC算法相关头文件
#include "foc_utils.h"         // FOC工具函数
#include "gpio.h"              // GPIO控制
#include <stdio.h>              // 标准输入输出
#include "tim.h"               // 定时器相关
      // Flash存储相关

#include "BspDriver.h"
#include "MT6701.h"
//#include "arm_math.h"

#define M1_Enable HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,GPIO_PIN_SET)    // 电机驱动使能
#define M1_Disable HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,GPIO_PIN_RESET) // 电机驱动关闭
#define PWM_Period 1700    // PWM周期，决定占空比最大值


extern float target; // 电机目标值（速度/角度）


long sensor_direction;         // 传感器方向（CW/CCW）
float voltage_power_supply;    // 电源电压
float voltage_limit;           // 电压限制
float voltage_sensor_align;    // 校准时施加的电压
int  pole_pairs;               // 电机极对数
unsigned long open_loop_timestamp; // 开环控制时间戳
float velocity_limit;          // 速度限制


// 主要函数声明
int alignSensor(void);                         // 传感器校准
float velocityOpenloop(float target_velocity); // 开环速度控制
float angleOpenloop(float target_angle);       // 开环角度控制
/******************************************************************************/

// 电机初始化，设置初始参数并使能驱动
void Motor_init(void)
{
//	printf("MOT: Init\r\n");
	// 校准电压不能超过电压限制
	if(voltage_sensor_align > voltage_limit)
		voltage_sensor_align = voltage_limit;
	// 默认极对数
	pole_pairs=7;
	// 传感器方向未知
	sensor_direction=UNKNOWN;

//	printf("MOT: Enable driver.\r\n");
}
/******************************************************************************/

// FOC初始化，尝试从Flash读取参数，失败则自动校准
void Motor_initFOC(void)
{
	// 读取Flash存储的极对数、零电气角度、传感器方向
	// if(Flash_ReadMotorParam(&pole_pairs, &zero_electric_angle, (int*)&sensor_direction) == -1) //尝试读取Flash数据
	// {
	// 	// 如果读取失败，则进行传感器校准
	// 	if(alignSensor()) //读取识别则进行电机校准，检测零点偏移量和极对数
	// 		Flash_SaveMotorParam(pole_pairs, zero_electric_angle, sensor_direction); //校准数据存入Flash
	// }

	alignSensor(); //强制每次上电都校准
	// 更新轴角度，保证上电后速度为0
	//sensor_direction=-1;
	HAL_Delay(5);
	shaft_angle = shaftAngle();// shaft angle
	HAL_Delay(200);
}
/******************************************************************************/

// 传感器自动校准流程
// 1. 让电机正向转动一个电气周期，记录中间角度
// 2. 反向转动一个电气周期，记录末端角度
// 3. 判断传感器方向（CW/CCW）
// 4. 校验极对数，必要时重新估算
// 5. 计算零电气角度
int alignSensor(void)
{
	long i;
	float angle;
	float mid_angle,end_angle;
	float moved;

//	// 正向转动一个电气周期
//	for(i=0; i<=500; i++)
//	{
//		angle = _3PI_2 + _2PI * i / 500.0;
//		setPhaseVoltage(voltage_sensor_align, 0,  angle); // 施加电压
//		HAL_Delay(2); // 延时，保证电机响应
//	}
//	mid_angle=angleRead(); // 记录中间角度
//	uart_printf(mid_angle*1000);
//	// 反向转动一个电气周期
//	for(i=500; i>=0; i--) 
//	{
//		angle = _3PI_2 + _2PI * i / 500.0 ;
//		setPhaseVoltage(voltage_sensor_align, 0,  angle);
//		HAL_Delay(2);
//	}
//	end_angle=angleRead(); // 记录末端角度
//	uart_printf(end_angle*1000);
//	setPhaseVoltage(0, 0, 0); // 停止施加电压
//	HAL_Delay(200);

//    
//	moved =  fabs(mid_angle - end_angle); // 计算角度变化
//	// 如果角度几乎没有变化，说明传感器未检测到运动
//	if((mid_angle == end_angle)||(moved < 0.02))  //相等或者几乎没有动
//	{
////		M1_Disable;    //电机检测不正常，关闭驱动
////		return 0;
//	}
//	// 判断方向
//	else if(mid_angle < end_angle||mid_angle>_PI+ end_angle)
//	{
//		sensor_direction=CCW;
//	}
//	else
//	{
//		sensor_direction=CW;
//	}
//	uart_printf(sensor_direction);
//  uart_printf(pole_pairs=_2PI/moved+0.5);
//	if( fabs(moved*pole_pairs - _2PI) > 0.5 )  // 0.5是经验值，可调整
//	{
//		pole_pairs=_2PI/moved+0.5;     //重新估算极对数，四舍五入
//  }
//	else
//		;
	sensor_direction=CCW;
	pole_pairs = 7;
	// 计算零电气角度
	setPhaseVoltage(voltage_sensor_align, 0,  _3PI_2);  //施加电压
	HAL_Delay(1700);
	zero_electric_angle = _normalizeAngle(_electricalAngle(sensor_direction*angleRead(), pole_pairs));
	uart_printf(0);
	uart_printf(zero_electric_angle*10000);
	HAL_Delay(20);
    
	setPhaseVoltage(0, 0, 0); // 停止施加电压
	HAL_Delay(200);
    
	return 1; // 校准成功
}
/******************************************************************************/
/***************************************
功能：Clark变换
形参：三相电流以及alpha_beta电流
说明：由三相互差120度变换到两相互差90度
***************************************/
void Clarke_Transf(float Current_abc_temp[3],float Current_alpha_beta_temp[2])
{
  Current_alpha_beta_temp[0] = (Current_abc_temp[0] - (Current_abc_temp[1] + Current_abc_temp[2]) * 0.5F) * 2.0F / 3.0F;
  Current_alpha_beta_temp[1] = (Current_abc_temp[1] - Current_abc_temp[2]) * 0.866025388F * 2.0F / 3.0F;
}
/***************************************
功能：COS_SIN值计算
形参：角度以及COS_SIN结构体
说明：COS_SIN值计算
***************************************/
//void Angle_To_Cos_Sin(real32_T angle_temp,TRANSF_COS_SIN_DEF* cos_sin_temp)
//{
//  cos_sin_temp->Cos = arm_cos_f32(angle_temp);
//  cos_sin_temp->Sin = arm_sin_f32(angle_temp);
//}
/***************************************
功能：PARK变换
形参：alpha_beta电流、COS_SIN值、DQ轴电流
说明：交流变直流
***************************************/
void Park_Transf(float Current_alpha_beta_temp[2],float angle_el,float current_dq_temp[2])
{
  current_dq_temp[0] = Current_alpha_beta_temp[0] *_cos(angle_el) + Current_alpha_beta_temp[1] *_sin(angle_el);
  current_dq_temp[1] = -Current_alpha_beta_temp[0] * _sin(angle_el) + Current_alpha_beta_temp[1] * _cos(angle_el);
}
// FOC主循环，更新电机状态并输出电压
void loopFOC(void)
{
	shaft_angle = shaftAngle();// 轴角度
	electrical_angle = electricalAngle();// 电气角度（需先更新轴角度）
	setPhaseVoltage(voltage.q, voltage.d, electrical_angle);
}
/******************************************************************************/

void setTargetVotage(float target_q,float target_d)
{
	voltage.q = target_q;
	voltage.d = target_d;
}
/******************************************************************************/

// 计算并设置三相PWM占空比，实现SVPWM空间矢量控制
// Uq: q轴电压，Ud: d轴电压，angle_el: 电气角度
void setPhaseVoltage(float Uq, float Ud, float angle_el)
{
	float Uout;      // 输出电压归一化值
	uint32_t sector; // SVPWM扇区编号
	float T0,T1,T2;  // SVPWM时间参数
	float Ta,Tb,Tc;  // 三相占空比
	// 判断是否同时设置了Ud和Uq
	if(Ud) // only if Ud and Uq set 
	{
		// 计算输出电压幅值，归一化到电源电压
		Uout = _sqrt(Ud*Ud + Uq*Uq) / voltage_power_supply;
		// 角度归一化到0~2pi
		angle_el = _normalizeAngle(angle_el + atan2(Uq, Ud));
	}
	else
	{
		// 只设置Uq，无需atan2和sqrt
		Uout = Uq / voltage_power_supply;
		angle_el = _normalizeAngle(angle_el + _PI_2);
	}
	// 限制最大输出幅值，防止过调制
	if(Uout> 0.577)Uout= 0.577;
	if(Uout<-0.577)Uout=-0.577;
	// 计算当前电气角度对应的SVPWM扇区
	sector = (angle_el / _PI_3) + 1;
	// 计算SVPWM各时间参数
	T1 = _SQRT3*_sin(sector*_PI_3 - angle_el) * Uout;
	T2 = _SQRT3*_sin(angle_el - (sector-1.0)*_PI_3) * Uout;
	T0 = 1 - T1 - T2;
	// 根据扇区编号分配三相占空比
	switch(sector)
	{
		case 1:
			Ta = T1 + T2 + T0/2;
			Tb = T2 + T0/2;
			Tc = T0/2;
			break;
		case 2:
			Ta = T1 +  T0/2;
			Tb = T1 + T2 + T0/2;
			Tc = T0/2;
			break;
		case 3:
			Ta = T0/2;
			Tb = T1 + T2 + T0/2;
			Tc = T2 + T0/2;
			break;
		case 4:
			Ta = T0/2;
			Tb = T1+ T0/2;
			Tc = T1 + T2 + T0/2;
			break;
		case 5:
			Ta = T2 + T0/2;
			Tb = T0/2;
			Tc = T1 + T2 + T0/2;
			break;
		case 6:
			Ta = T1 + T2 + T0/2;
			Tb = T0/2;
			Tc = T1 + T0/2;
			break;
		default:  // 错误状态，全部置零
			Ta = 0;
			Tb = 0;
			Tc = 0;
	}
	// 设置定时器PWM占空比，实现三相电压输出
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,Ta*PWM_Period);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,Tb*PWM_Period);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,Tc*PWM_Period);
	//uart_printf3f(Ta,Tb,Tc);
}
