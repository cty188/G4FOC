#ifndef USERCAN_H
#define USERCAN_H

#include <stdint.h>

// 发送一帧固定测试字符串（"HelloCAN"）
void CAN_Test_Send(void);

// 发送一帧标准ID的CAN数据（经典CAN，最长8字节）
// id: 11位标准ID
// data: 数据指针
// len: 数据长度(0-8)
int UserCAN_SendStd(uint16_t id, const uint8_t* data, uint8_t len);

// 解包 8 字节帧：
// - 前 6 字节无意义
// - 第 7 字节低 4 位 与 第 8 字节 8 位 共同组成 12 位无符号数 [0..4095]
// - 线性映射到 float 区间 [-10, 10]，映射关系：0 -> -10，4095 -> +10
// 参数：
//   data: 指向接收的帧数据
//   len:  数据长度，需 >= 8
//   out_value: 输出映射后的浮点值
// 返回：0 成功；<0 失败（参数或长度非法）
int UserCAN_DecodeAmplitude12(const uint8_t* data, uint8_t len, float* out_value);

// 发送实时位置（单位rad）。
// 将 [-12.5, 12.5] 映射到 16bit 无符号，编码至8字节数据的第2、3字节（高字节在前）。
void UserCAN_SendPosition(uint16_t id, float pos_rad, float vel_rad_s);


#endif // USERCAN_H
