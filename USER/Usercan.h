#ifndef USERCAN_H
#define USERCAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 发送一帧固定测试字符串（"HelloCAN"）
void CAN_Test_Send(void);

// 发送一帧标准ID的CAN数据（经典CAN，最长8字节）
// id: 11位标准ID
// data: 数据指针
// len: 数据长度(0-8)
int UserCAN_SendStd(uint16_t id, const uint8_t* data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif // USERCAN_H
