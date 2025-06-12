#ifndef __RS485_TASK_H__
#define __RS485_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"


/* 定义RS485通信相关宏 */
#define RS485_RX_BUFFER_SIZE     256
#define RS485_TX_BUFFER_SIZE     512

/* 定义命令码 */
#define CMD_QUERY_STATUS         0x01    // 查询设备状态
#define CMD_GET_ANGLE            0x02    // 获取角度传感器数据
#define CMD_GET_IMU1_QUAT        0x03    // 获取IMU1四元数
#define CMD_GET_IMU1_ACCEL       0x04    // 获取IMU1加速度
#define CMD_GET_IMU1_GYRO        0x05    // 获取IMU1角速度
#define CMD_GET_IMU2_QUAT        0x06    // 获取IMU2四元数
#define CMD_GET_IMU2_ACCEL       0x07    // 获取IMU2加速度
#define CMD_GET_IMU2_GYRO        0x08    // 获取IMU2角速度
#define CMD_GET_IMU1_ALL         0x09    // 获取IMU1全部数据
#define CMD_GET_IMU2_ALL         0x0A    // 获取IMU2全部数据
#define CMD_GET_ALL_DATA         0x0B    // 获取所有传感器数据
#define CMD_GET_ALL_AUTO_START   0x0C    // 查询设备状态
#define CMD_GET_ALL_AUTO_STOP    0x0D    // 查询设备状态

/* 定义通信协议帧格式 - 3字节帧头和帧尾 */
#define FRAME_HEADER_SIZE        3       // 帧头大小
#define FRAME_TAIL_SIZE          3       // 帧尾大小
#define SLAVE_ADDRESS            0x01    // 从机地址




extern uint8_t frameReceived ;
extern uint8_t frameHeaderPos;
extern uint8_t RS485_RxBuffer[RS485_RX_BUFFER_SIZE];
extern uint8_t RS485_TxBuffer[RS485_TX_BUFFER_SIZE];

/* 函数声明 */
void RS485_Init(void);
void RS485_EnableRxMode(void);
void RS485_EnableTxMode(void);
void RS485_Send(uint8_t *data, uint16_t size);
void ProcessCommand(void);
uint8_t CalculateChecksum(uint8_t *data, uint16_t length);
bool VerifyChecksum(uint8_t *buffer, uint16_t length);
bool IsFrameHeaderFound(uint8_t *buffer, uint16_t startPos);
bool IsFrameTailFound(uint8_t *buffer, uint16_t startPos);



#ifdef __cplusplus
}
#endif

#endif

