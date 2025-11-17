#ifndef __RS485_TASK_H__
#define __RS485_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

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
#define CMD_GET_ALL_AUTO_START   0x0C    // 自动回传启动
#define CMD_GET_ALL_AUTO_STOP    0x0D    // 自动回传关闭

#define CMD_GET_IMU1_MAG         0x0E 	 // 获取IMU1磁力计数据
#define CMD_GET_IMU2_MAG         0x0F 	 // 获取IMU2磁力计数据

// ----------------- IMU校准相关命令 -----------------
#define CMD_SET_IMU1_ACC_BIAS	 0x10    // 设置IMU1加速度计校准参数（3*4）
#define CMD_SET_IMU2_ACC_BIAS	 0x11    // 设置IMU2加速度计校准参数

#define CMD_SET_IMU1_GYRO_BIAS	 0x12    // 设置IMU1陀螺仪校准参数（3*4）
#define CMD_SET_IMU2_GYRO_BIAS	 0x13    // 设置IMU2陀螺仪校准参数

#define CMD_SET_IMU1_MAG_BIAS	 0x14    // 设置IMU1磁力计校准参数（3*4）
#define CMD_SET_IMU2_MAG_BIAS	 0x15    // 设置IMU2磁力计校准参数

#define CMD_SET_IMU1_ACC_MAT	 0x16    // 设置IMU1加速度计校准参数（9*4）
#define CMD_SET_IMU2_ACC_MAT	 0x17    // 设置IMU2加速度计校准参数

#define CMD_SET_IMU1_MAG_MAT	 0x18    // 设置IMU1磁力计校准参数（9*4）
#define CMD_SET_IMU2_MAG_MAT	 0x19    // 设置IMU2磁力计校准参数

#define CMD_LOAD_CALIBRATION	 0x1A    // 加载IMU校准数据

#define CMD_SET_RUN				 0x1B    // 设置IMU运行状态
#define CMD_SET_STOP			 0x1C    // 设置IMU停止状态
#define CMD_SET_CALIB			 0x1D    // 设置IMU校准状态
// --------------------------------------------------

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
void RS485_AUTO_Send(void);
void ProcessCommand(void);
uint8_t CalculateChecksum(uint8_t *data, uint16_t length);
bool VerifyChecksum(uint8_t *buffer, uint16_t length);
bool IsFrameHeaderFound(uint8_t *buffer, uint16_t startPos);
bool IsFrameTailFound(uint8_t *buffer, uint16_t startPos);



#ifdef __cplusplus
}
#endif

#endif

