/* 包含所需头文件 */
#include "main.h"
#include "usart.h"
#include "gpio.h"
//#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "imu_task.h"
#include "RS485_task.h"
#include "global_param.h"

/* 外部变量声明 */
extern UART_HandleTypeDef huart2; // RS485通信使用的UART2
extern DeviceInitStatus g_device_status;
extern SystemState g_system_state;

/* 数据缓冲区 */
uint8_t RS485_RxBuffer[RS485_RX_BUFFER_SIZE];
uint8_t RS485_TxBuffer[RS485_TX_BUFFER_SIZE];
uint8_t RS485_RxCount = 0;
uint8_t frameReceived = 0;
bool headerFound = false;
bool tailFound = false;
uint16_t headerPos = 0;
uint32_t lastReceiveTime = 0; // 新增：最后一次接收数据的时间

/* 三字节帧头和帧尾 */
const uint8_t FRAME_HEADER[FRAME_HEADER_SIZE] = {0xA5, 0xEA, 0xA7}; // 帧头: A5 5A A5
const uint8_t FRAME_TAIL[FRAME_TAIL_SIZE] = {0x5B, 0xAB, 0xCA};     // 帧尾: 5A A5 5A

/**
 * @brief 初始化RS485通信
 */
void RS485_Init(void) {
    // 初始化变量
    RS485_RxCount = 0;
    frameReceived = 0;
    headerFound = false;
    tailFound = false;
    headerPos = 0;
    lastReceiveTime = HAL_GetTick();

    // 初始化为接收模式
    RS485_EnableRxMode();
    
    // 使能UART接收中断
    HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
    printf("[RS485]Initialization complete. Waiting for data...\r\n");
}

/**
 * @brief 切换到RS485接收模式
 */
void RS485_EnableRxMode(void) {
    // 当CUBEMX中配置了硬件流控制(RS485)时，STM32会自动控制DE/RE引脚
    // 因此这里不需要手动设置GPIO
}

/**
 * @brief 切换到RS485发送模式
 */
void RS485_EnableTxMode(void) {
    // 当CUBEMX中配置了硬件流控制(RS485)时，STM32会自动控制DE/RE引脚
    // 因此这里不需要手动设置GPIO
}

/**
 * @brief 检查是否找到帧头
 * @param buffer 数据缓冲区
 * @param startPos 起始位置
 * @return 是否找到帧头
 */
bool IsFrameHeaderFound(uint8_t *buffer, uint16_t startPos) {
    if (startPos + FRAME_HEADER_SIZE > RS485_RX_BUFFER_SIZE) {
        return false;
    }

    for (int i = 0; i < FRAME_HEADER_SIZE; i++) {
        if (buffer[startPos + i] != FRAME_HEADER[i]) {
            return false;
        }
    }
    return true;
}

/**
 * @brief 检查是否找到帧尾
 * @param buffer 数据缓冲区
 * @param startPos 起始位置
 * @return 是否找到帧尾
 */
bool IsFrameTailFound(uint8_t *buffer, uint16_t startPos) {
    if (startPos + FRAME_TAIL_SIZE > RS485_RX_BUFFER_SIZE) {
        return false;
    }

    for (int i = 0; i < FRAME_TAIL_SIZE; i++) {
        if (buffer[startPos + i] != FRAME_TAIL[i]) {
            return false;
        }
    }
    return true;
}

/**
 * @brief 通过RS485发送数据
 * @param data 要发送的数据
 * @param size 数据大小
 */
void RS485_Send(uint8_t *data, uint16_t size) {
    if (size == 0 || size > RS485_TX_BUFFER_SIZE) {
        return; // 添加大小检查，防止发送空数据或溢出
    }

    // 切换到发送模式
    RS485_EnableTxMode();
    
    // 发送数据
    HAL_UART_Transmit(&huart2, data, size, 100);
    
    // 切换回接收模式
    RS485_EnableRxMode();
    
    // 重置接收状态
    RS485_RxCount = 0;
    headerFound = false;
    tailFound = false;
    frameReceived = 0;

    // 重新启动接收中断
    HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
}

/**
 * @brief 计算校验和
 * @param data 数据缓冲区
 * @param length 数据长度
 * @return 校验和
 */
uint8_t CalculateChecksum(uint8_t *data, uint16_t length) {
    if (data == NULL || length == 0) {
        return 0; // 防止空指针和零长度
    }

    uint8_t sum = 0;
    for (uint16_t i = 0; i < length; i++) {
        sum += data[i];
    }
    return sum;
}

/**
 * @brief 验证接收到的数据的校验和
 * @param buffer 数据缓冲区
 * @param length 数据长度（包括校验和字节）
 * @return 校验和是否正确
 */
bool VerifyChecksum(uint8_t *buffer, uint16_t length) {
    if (buffer == NULL || length < (FRAME_TAIL_SIZE + 1)) {
        return false; // 添加更严格的检查
    }
    
    uint8_t receivedChecksum = buffer[length - FRAME_TAIL_SIZE - 1];
    uint8_t calculatedChecksum = CalculateChecksum(buffer, length - FRAME_TAIL_SIZE - 1);
    
    return (receivedChecksum == calculatedChecksum);
}

/**
 * @brief 处理接收到的命令
 */
void ProcessCommand(void) {
    // 使用全局变量，不要重新定义
    uint16_t tailPos = 0;
    bool foundTail = false;

    // 如果没找到帧头，先找帧头
    if (!headerFound) {
        for (uint16_t i = 0; i <= RS485_RxCount - FRAME_HEADER_SIZE; i++) {
            if (IsFrameHeaderFound(RS485_RxBuffer, i)) {
                headerPos = i;
                headerFound = true;
                break;
            }
        }

        if (!headerFound) {
            RS485_RxCount = 0;
            printf("[RS-485]Header found!\r\n");
            HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
            return;
        }
    }
    
    // 查找帧尾
    for (uint16_t i = headerPos + FRAME_HEADER_SIZE; i <= RS485_RxCount - FRAME_TAIL_SIZE; i++) {
        if (IsFrameTailFound(RS485_RxBuffer, i)) {
            tailPos = i;
            foundTail = true;
            break;
        }
    }

    if (!foundTail) {
        // 没有完整帧
        // 如果缓冲区快满了，需要移动数据或清空
        if (RS485_RxCount > (RS485_RX_BUFFER_SIZE / 2)) {
            // 将帧头移到缓冲区开始
            if (headerPos > 0) {
                memmove(RS485_RxBuffer, &RS485_RxBuffer[headerPos], RS485_RxCount - headerPos);
                RS485_RxCount -= headerPos;
                headerPos = 0;
            }
        }
        printf("!tailFound\r\n");
        HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[RS485_RxCount], 1);
        return;
    }

    // 现在我们有了完整的帧：帧头+地址+命令+数据+校验和+帧尾
    uint16_t frameLength = tailPos + FRAME_TAIL_SIZE - headerPos;

    // 检查最小帧长度
    if (frameLength < FRAME_HEADER_SIZE + 1 + 1 + 1 + FRAME_TAIL_SIZE) { // 帧头+地址+命令+校验和+帧尾
        // 帧太短，无效
        RS485_RxCount = 0;
        headerFound = false;
        tailFound = false;
        HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
        printf("Incomplete frame received, length: %d\r\n", frameLength);
        return;
    }
    
    // 验证从机地址
    if (RS485_RxBuffer[headerPos + FRAME_HEADER_SIZE] != SLAVE_ADDRESS) {
        // 不是发给本从机的
        RS485_RxCount = 0;
        headerFound = false;
        tailFound = false;
        // 重新启动接收中断
        HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
        printf("Invalid slave address\r\n");
        return;
    }
    
    // 验证校验和
    if (!VerifyChecksum(&RS485_RxBuffer[headerPos], frameLength)) {
        // 校验和错误
        RS485_RxCount = 0;
        headerFound = false;
        tailFound = false;
        // 重新启动接收中断
        HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
        printf("Checksum verification failed\r\n");
        return;
    }
    
    // 获取命令码
    uint8_t cmd_idx = headerPos + FRAME_HEADER_SIZE + 1; 	// 命令码在地址后面
    uint8_t rx_data_idx = cmd_idx + 1; 						// 数据从命令码后面开始
    uint8_t cmd = RS485_RxBuffer[cmd_idx];

    // 开始构建响应
    uint16_t txIndex = 0;
    
    // 添加帧头
    for (int i = 0; i < FRAME_HEADER_SIZE; i++) {
        RS485_TxBuffer[txIndex++] = FRAME_HEADER[i];
    }

    // 添加从机地址
    RS485_TxBuffer[txIndex++] = SLAVE_ADDRESS;
    
    // 添加命令码
    RS485_TxBuffer[txIndex++] = cmd;

    // 根据命令添加相应数据
    switch (cmd) {
        case CMD_QUERY_STATUS: {
            // 获取设备初始化状态
            RS485_TxBuffer[txIndex++] = g_device_status.imu_up_init;
            RS485_TxBuffer[txIndex++] = g_device_status.imu_down_init;
            RS485_TxBuffer[txIndex++] = g_device_status.mt6835_cs1_init;
            
            // 如果有错误信息，添加到响应中
            if (g_device_status.error_message != NULL && strlen(g_device_status.error_message) > 0) {
                uint8_t errLen = strlen(g_device_status.error_message);
                // 限制错误信息长度，防止溢出
                if (errLen > 50) errLen = 50;
                RS485_TxBuffer[txIndex++] = errLen; // 错误信息长度
                memcpy(&RS485_TxBuffer[txIndex], g_device_status.error_message, errLen);
                txIndex += errLen;
            } else {
                RS485_TxBuffer[txIndex++] = 0; // 无错误信息
            }
            break;
        }
        
        case CMD_GET_ANGLE: {
            // 获取角度传感器数据
            float angle = g_system_state.encoder1.angle;
            memcpy(&RS485_TxBuffer[txIndex], &angle, sizeof(float));
            txIndex += sizeof(float);
            break;
        }
        
        case CMD_GET_IMU1_QUAT: {
        	if(imu_is_run()){
        		// 获取IMU1四元数
				float w = g_system_state.imu_up.quat.w;
				float x = g_system_state.imu_up.quat.x;
				float y = g_system_state.imu_up.quat.y;
				float z = g_system_state.imu_up.quat.z;

				memcpy(&RS485_TxBuffer[txIndex], &w, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &x, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &y, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &z, sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
        	}
        	else{
        		RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
        	}
            break;
        }
        
        case CMD_GET_IMU1_ACCEL: {
        	if(imu_is_calib()||imu_is_run()){
        		// 获取IMU1加速度
				float ax = g_system_state.imu_up.acc.x;
				float ay = g_system_state.imu_up.acc.y;
				float az = g_system_state.imu_up.acc.z;

				memcpy(&RS485_TxBuffer[txIndex], &ax, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &ay, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &az, sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
			}
			else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}

            break;
        }
        
        case CMD_GET_IMU1_GYRO: {
        	if(imu_is_calib()||imu_is_run()){
				// 获取IMU1角速度
				float gx = g_system_state.imu_up.gyro.x;
				float gy = g_system_state.imu_up.gyro.y;
				float gz = g_system_state.imu_up.gyro.z;

				memcpy(&RS485_TxBuffer[txIndex], &gx, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gy, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gz, sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
			}
			else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}
            break;
        }
        
        case CMD_GET_IMU2_QUAT: {
        	if(imu_is_run()){
        		// 获取IMU2四元数
				float w = g_system_state.imu_down.quat.w;
				float x = g_system_state.imu_down.quat.x;
				float y = g_system_state.imu_down.quat.y;
				float z = g_system_state.imu_down.quat.z;

				memcpy(&RS485_TxBuffer[txIndex], &w, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &x, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &y, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &z, sizeof(float));
				txIndex += sizeof(float);
				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
        	}
        	else{
        		RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
        	}
            break;
        }
        
        case CMD_GET_IMU2_ACCEL: {
        	if(imu_is_calib()||imu_is_run()){
				// 获取IMU2加速度
				float ax = g_system_state.imu_down.acc.x;
				float ay = g_system_state.imu_down.acc.y;
				float az = g_system_state.imu_down.acc.z;

				memcpy(&RS485_TxBuffer[txIndex], &ax, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &ay, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &az, sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
			}
			else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}
            break;
        }
        
        case CMD_GET_IMU2_GYRO: {
        	if(imu_is_calib()||imu_is_run()){
				// 获取IMU2角速度
				float gx = g_system_state.imu_down.gyro.x;
				float gy = g_system_state.imu_down.gyro.y;
				float gz = g_system_state.imu_down.gyro.z;

				memcpy(&RS485_TxBuffer[txIndex], &gx, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gy, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gz, sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
			}
			else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}
            break;
        }
        
        case CMD_GET_IMU1_ALL: {
        	if(imu_is_run()){
				// 获取IMU1所有数据（四元数、加速度、角速度）
				// 四元数
				float w = g_system_state.imu_up.quat.w;
				float x = g_system_state.imu_up.quat.x;
				float y = g_system_state.imu_up.quat.y;
				float z = g_system_state.imu_up.quat.z;

				memcpy(&RS485_TxBuffer[txIndex], &w, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &x, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &y, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &z, sizeof(float));
				txIndex += sizeof(float);

				// 加速度
				float ax = g_system_state.imu_up.acc.x;
				float ay = g_system_state.imu_up.acc.y;
				float az = g_system_state.imu_up.acc.z;

				memcpy(&RS485_TxBuffer[txIndex], &ax, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &ay, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &az, sizeof(float));
				txIndex += sizeof(float);

				// 角速度
				float gx = g_system_state.imu_up.gyro.x;
				float gy = g_system_state.imu_up.gyro.y;
				float gz = g_system_state.imu_up.gyro.z;

				memcpy(&RS485_TxBuffer[txIndex], &gx, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gy, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gz, sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
			}
			else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}

            break;
        }
        
        case CMD_GET_IMU2_ALL: {
        	if(imu_is_run()){
				// 获取IMU2所有数据（四元数、加速度、角速度）
				// 四元数
				float w = g_system_state.imu_down.quat.w;
				float x = g_system_state.imu_down.quat.x;
				float y = g_system_state.imu_down.quat.y;
				float z = g_system_state.imu_down.quat.z;

				memcpy(&RS485_TxBuffer[txIndex], &w, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &x, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &y, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &z, sizeof(float));
				txIndex += sizeof(float);

				// 加速度
				float ax = g_system_state.imu_down.acc.x;
				float ay = g_system_state.imu_down.acc.y;
				float az = g_system_state.imu_down.acc.z;

				memcpy(&RS485_TxBuffer[txIndex], &ax, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &ay, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &az, sizeof(float));
				txIndex += sizeof(float);

				// 角速度
				float gx = g_system_state.imu_down.gyro.x;
				float gy = g_system_state.imu_down.gyro.y;
				float gz = g_system_state.imu_down.gyro.z;

				memcpy(&RS485_TxBuffer[txIndex], &gx, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gy, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &gz, sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
			}
			else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}
            break;
        }
        
        case CMD_GET_ALL_DATA: {
            // 检查剩余空间，确保不会溢出
            if (txIndex + 25 * sizeof(float) > RS485_TX_BUFFER_SIZE) {
                // 如果空间不足，返回错误
                RS485_TxBuffer[txIndex++] = 0xFF; // 错误代码
                break;
            }

            // 获取所有传感器数据（角度+IMU1全部+IMU2全部）
            // 角度
            float angle = g_system_state.encoder1.angle;
            memcpy(&RS485_TxBuffer[txIndex], &angle, sizeof(float));
            txIndex += sizeof(float);
            
            if(imu_is_run()){
				// IMU1数据
            	// 四元数
            	float w1 = g_system_state.imu_up.quat.w;
				float x1 = g_system_state.imu_up.quat.x;
				float y1 = g_system_state.imu_up.quat.y;
				float z1 = g_system_state.imu_up.quat.z;

				memcpy(&RS485_TxBuffer[txIndex], &w1, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &x1, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &y1, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &z1, sizeof(float));
				txIndex += sizeof(float);

				// 加速度
//				float ax1 = g_system_state.imu_up.acc.x;
//				float ay1 = g_system_state.imu_up.acc.y;
//				float az1 = g_system_state.imu_up.acc.z;
//
//				memcpy(&RS485_TxBuffer[txIndex], &ax1, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &ay1, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &az1, sizeof(float));
//				txIndex += sizeof(float);
//
//				// 角速度
//				float gx1 = g_system_state.imu_up.gyro.x;
//				float gy1 = g_system_state.imu_up.gyro.y;
//				float gz1 = g_system_state.imu_up.gyro.z;
//
//				memcpy(&RS485_TxBuffer[txIndex], &gx1, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &gy1, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &gz1, sizeof(float));
//				txIndex += sizeof(float);

				// IMU2数据
				// 四元数
				float w2 = g_system_state.imu_down.quat.w;
				float x2 = g_system_state.imu_down.quat.x;
				float y2 = g_system_state.imu_down.quat.y;
				float z2 = g_system_state.imu_down.quat.z;

				memcpy(&RS485_TxBuffer[txIndex], &w2, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &x2, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &y2, sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex], &z2, sizeof(float));
				txIndex += sizeof(float);

				// 加速度
//				float ax2 = g_system_state.imu_down.acc.x;
//				float ay2 = g_system_state.imu_down.acc.y;
//				float az2 = g_system_state.imu_down.acc.z;
//
//				memcpy(&RS485_TxBuffer[txIndex], &ax2, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &ay2, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &az2, sizeof(float));
//				txIndex += sizeof(float);
//
//				// 角速度
//				float gx2 = g_system_state.imu_down.gyro.x;
//				float gy2 = g_system_state.imu_down.gyro.y;
//				float gz2 = g_system_state.imu_down.gyro.z;
//
//				memcpy(&RS485_TxBuffer[txIndex], &gx2, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &gy2, sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex], &gz2, sizeof(float));
//				txIndex += sizeof(float);
            }
            RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
            break;
        }
        
        case CMD_GET_ALL_AUTO_START:{

        	AUTO_SEND_SENSOR_DATA = 1;

            // 获取设备初始化状态
            RS485_TxBuffer[txIndex++] = g_device_status.imu_up_init;
            RS485_TxBuffer[txIndex++] = g_device_status.imu_down_init;
            RS485_TxBuffer[txIndex++] = g_device_status.mt6835_cs1_init;

            // 如果有错误信息，添加到响应中
            if (g_device_status.error_message != NULL && strlen(g_device_status.error_message) > 0) {
                uint8_t errLen = strlen(g_device_status.error_message);
                // 限制错误信息长度，防止溢出
                if (errLen > 50) errLen = 50;
                RS485_TxBuffer[txIndex++] = errLen; // 错误信息长度
                memcpy(&RS485_TxBuffer[txIndex], g_device_status.error_message, errLen);
                txIndex += errLen;
            } else {
                RS485_TxBuffer[txIndex++] = 0; // 无错误信息
            }

        	break;
        }

        case CMD_GET_ALL_AUTO_STOP:{

        	AUTO_SEND_SENSOR_DATA = 0;

            // 获取设备初始化状态
            RS485_TxBuffer[txIndex++] = g_device_status.imu_up_init;
            RS485_TxBuffer[txIndex++] = g_device_status.imu_down_init;
            RS485_TxBuffer[txIndex++] = g_device_status.mt6835_cs1_init;

            // 如果有错误信息，添加到响应中
            if (g_device_status.error_message != NULL && strlen(g_device_status.error_message) > 0) {
                uint8_t errLen = strlen(g_device_status.error_message);
                // 限制错误信息长度，防止溢出
                if (errLen > 50) errLen = 50;
                RS485_TxBuffer[txIndex++] = errLen; // 错误信息长度
                memcpy(&RS485_TxBuffer[txIndex], g_device_status.error_message, errLen);
                txIndex += errLen;
            } else {
                RS485_TxBuffer[txIndex++] = 0; // 无错误信息
            }

        	break;
        }

        case CMD_GET_IMU1_MAG:{
        	if(imu_is_run()||imu_is_calib()){
				float mx = g_system_state.imu_up.mag.x;
				float my = g_system_state.imu_up.mag.y;
				float mz = g_system_state.imu_up.mag.z;

				memcpy(&RS485_TxBuffer[txIndex],&mx,sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex],&my,sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex],&mz,sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
        	}
        	else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}
        	break;
        }

        case CMD_GET_IMU2_MAG:{
        	if(imu_is_run()||imu_is_calib()){
				float mx = g_system_state.imu_down.mag.x;
				float my = g_system_state.imu_down.mag.y;
				float mz = g_system_state.imu_down.mag.z;

				memcpy(&RS485_TxBuffer[txIndex],&mx,sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex],&my,sizeof(float));
				txIndex += sizeof(float);
				memcpy(&RS485_TxBuffer[txIndex],&mz,sizeof(float));
				txIndex += sizeof(float);

				RS485_TxBuffer[txIndex++] = 0x00; // 成功代码
			}
			else{
				RS485_TxBuffer[txIndex++] = 0xFF; // 失败代码
			}
			break;
		}

        // 设置IMU1加速度零偏
        case CMD_SET_IMU1_ACC_BIAS: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 3 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float acc_bias[3];
				memcpy(&acc_bias[0], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&acc_bias[1], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&acc_bias[2], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);

				// set acc bias
				imu_set_acc_bias(0,acc_bias);

				// write to tx buffer for response
//				memcpy(&RS485_TxBuffer[txIndex],&acc_bias[0],sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex],&acc_bias[1],sizeof(float));
//				txIndex += sizeof(float);
//				memcpy(&RS485_TxBuffer[txIndex],&acc_bias[2],sizeof(float));
//				txIndex += sizeof(float);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
        	break;
        }

        // 设置IMU2加速度零偏
        case CMD_SET_IMU2_ACC_BIAS: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 3 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float acc_bias[3];
				memcpy(&acc_bias[0], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&acc_bias[1], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&acc_bias[2], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);

				// set acc bias
				imu_set_acc_bias(1,acc_bias);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		}

        // 设置IMU1陀螺仪零偏
		case CMD_SET_IMU1_GYRO_BIAS: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 3 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float gyro_bias[3];
				memcpy(&gyro_bias[0], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&gyro_bias[1], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&gyro_bias[2], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);

				// set gyro bias
				imu_set_gyro_bias(0,gyro_bias);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		}

		// 设置IMU2陀螺仪零偏
		case CMD_SET_IMU2_GYRO_BIAS: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 3 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float gyro_bias[3];
				memcpy(&gyro_bias[0], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&gyro_bias[1], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&gyro_bias[2], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);

				// set gyro bias
				imu_set_gyro_bias(1,gyro_bias);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		}

		// 设置IMU1磁力计硬铁偏移
		case CMD_SET_IMU1_MAG_BIAS: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 3 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float mag_bias[3];
				memcpy(&mag_bias[0], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&mag_bias[1], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&mag_bias[2], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);

				// set mag hard iron bias
				imu_set_mag_bias(0,mag_bias);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		}

		// 设置IMU2磁力计硬铁偏移
		case CMD_SET_IMU2_MAG_BIAS: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 3 + FRAME_TAIL_SIZE &&
				imu_is_calib()) {

				float mag_bias[3];
				memcpy(&mag_bias[0], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&mag_bias[1], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);
				memcpy(&mag_bias[2], &RS485_RxBuffer[rx_data_idx], sizeof(float));
				rx_data_idx += sizeof(float);

				// set mag hard iron bias
				imu_set_mag_bias(1,mag_bias);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		}

		// 设置IMU1加速度修正矩阵
		case CMD_SET_IMU1_ACC_MAT:{
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 9 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float acc_mat[3][3];
				for (int i=0; i<3; i++) {
					for(int j=0 ;j<3; j++){
						memcpy(&acc_mat[i][j], &RS485_RxBuffer[rx_data_idx], sizeof(float));
						rx_data_idx += sizeof(float);
					}
				}

				// set mag soft iron matrix
				imu_set_acc_mat(0,acc_mat);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		};

		// 设置IMU2加速度修正矩阵
		case CMD_SET_IMU2_ACC_MAT:{
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 9 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float acc_mat[3][3];
				for (int i=0; i<3; i++) {
					for(int j=0 ;j<3; j++){
						memcpy(&acc_mat[i][j], &RS485_RxBuffer[rx_data_idx], sizeof(float));
						rx_data_idx += sizeof(float);
					}
				}

				// set mag soft iron matrix
				imu_set_acc_mat(1,acc_mat);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		};

		// 设置IMU1磁力计软铁矩阵
		case CMD_SET_IMU1_MAG_MAT: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 9 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float mag_soft[3][3];
				for (int i = 0; i < 3; i++) {
					for(int j = 0; j < 3; j++) {
						memcpy(&mag_soft[i][j], &RS485_RxBuffer[rx_data_idx], sizeof(float));
						rx_data_idx += sizeof(float);
					}
				}

				// set mag soft iron matrix
				imu_set_mag_mat(0,mag_soft);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		}

		// 设置IMU2磁力计软铁矩阵
		case CMD_SET_IMU2_MAG_MAT: {
			if (frameLength >= FRAME_HEADER_SIZE + 1 + sizeof(float) * 9 + FRAME_TAIL_SIZE &&
					imu_is_calib()) {
				float mag_soft[3][3];
				for (int i = 0; i < 3; i++) {
					for(int j = 0; j < 3; j++) {
						memcpy(&mag_soft[i][j], &RS485_RxBuffer[rx_data_idx], sizeof(float));
						rx_data_idx += sizeof(float);
					}
				}
				// set mag soft iron matrix
				imu_set_mag_mat(1,mag_soft);
				RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			}
			else {
				RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
			}
			break;
		}

		// IMU加载校准数据
		case CMD_LOAD_CALIBRATION:{
			imu_load_calib_flag = 1; 			// 设置标志位，表示需要加载校准数据
			RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			break;
		}

		case CMD_SET_RUN:{
			imu_set_run_flag = 1; 				// 设置IMU状态为运行
			RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			break;
		}

		case CMD_SET_STOP:{
			imu_set_stop_flag = 1; 				// 设置IMU状态为停止
			RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			break;
		}

		case CMD_SET_CALIB:{
			imu_set_calib_flag = 1; 			// 设置IMU状态为校准
			RS485_TxBuffer[txIndex++] = 0x00; 	// 成功代码
			break;
		}

		default:
            // 未知命令，返回错误代码
            RS485_TxBuffer[txIndex++] = 0xFF; 	// 错误代码
            break;
    }
    
    // 确保不会溢出
    if (txIndex + FRAME_TAIL_SIZE + 1 > RS485_TX_BUFFER_SIZE) {
        // 截断数据，只保留最基本的响应
        txIndex = FRAME_HEADER_SIZE + 2; // 帧头+地址+命令
        RS485_TxBuffer[txIndex++] = 0xFF; // 错误代码
    }

    // 计算校验和
    RS485_TxBuffer[txIndex] = CalculateChecksum(RS485_TxBuffer, txIndex);
    txIndex++;
    
    // 添加帧尾
    for (int i = 0; i < FRAME_TAIL_SIZE; i++) {
        RS485_TxBuffer[txIndex++] = FRAME_TAIL[i];
    }
    
    // 发送响应
    RS485_Send(RS485_TxBuffer, txIndex);
    
    // 清空接收状态
    RS485_RxCount = 0;
    headerFound = false;
    tailFound = false;
    frameReceived = 0;

    // 重新启动接收
    HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
}

/**
 * @brief UART接收中断回调函数
 * @param huart UART处理结构体指针
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        // 更新最后接收时间
        lastReceiveTime = HAL_GetTick();

//        printf("[RS485]Received byte:0x%02X\r\n", RS485_RxBuffer[RS485_RxCount]);
        // 增加接收计数器前检查边界
        if (RS485_RxCount < RS485_RX_BUFFER_SIZE - 1) {
            RS485_RxCount++;
        } else {
            // 缓冲区已满，需要重置
            RS485_RxCount = 0;
            headerFound = false;
            tailFound = false;
            frameReceived = 0;
            HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
            return;
        }

        // 查找帧头和帧尾
        if (headerFound) {
//        	printf("[RS485]Header found.\r\n");
            // 如果找到帧头，且之后有足够的数据，检查是否有帧尾
            if (RS485_RxCount - headerPos >= FRAME_HEADER_SIZE + FRAME_TAIL_SIZE) {
                // 帧尾检测位置
                uint16_t checkPos = RS485_RxCount - FRAME_TAIL_SIZE;

                // 如果新字节可能是帧尾的一部分，检查是否匹配
                if (RS485_RxBuffer[RS485_RxCount-1] == FRAME_TAIL[FRAME_TAIL_SIZE-1]) {
                    // 验证完整帧尾
                    if (IsFrameTailFound(RS485_RxBuffer, checkPos)) {
                        tailFound = true;
                        frameReceived = 1;

                        // 检查是否接收到完整帧
                        if (frameReceived) {
                            // 处理接收到的命令
                            ProcessCommand();
                            // 注意：ProcessCommand函数会重置接收状态并重新启动接收中断
                            return;
                        }
                    }
                }
            }
        } else {
//        	printf("[RS485]Header not found.\r\n");
            // 只在累积了足够多的数据后尝试查找帧头
            if (RS485_RxCount >= FRAME_HEADER_SIZE) {
                uint16_t checkPos = RS485_RxCount - FRAME_HEADER_SIZE;
                if (RS485_RxBuffer[RS485_RxCount-1] == FRAME_HEADER[FRAME_HEADER_SIZE-1]) {
                    if (IsFrameHeaderFound(RS485_RxBuffer, checkPos)) {
                        headerFound = true;
                        headerPos = checkPos;
                    }
                }
            }
        }

        // 检查超时 - 如果一段时间没有收到完整帧，重置状态
        if (headerFound && (HAL_GetTick() - lastReceiveTime > 1000)) { // 1秒超时
//        	printf("[RS485]Timeout.\r\n");

            RS485_RxCount = 0;
            headerFound = false;
            tailFound = false;
            frameReceived = 0;
            HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
            return;
        }

        // 如果缓冲区即将满但没有找到有效帧，整理缓冲区
        if (RS485_RxCount >= RS485_RX_BUFFER_SIZE - 10 && !tailFound) {
            // 如果找到帧头但没有帧尾，保留帧头之后的数据
            if (headerFound) {
                if (headerPos < RS485_RxCount) {
                    memmove(RS485_RxBuffer, &RS485_RxBuffer[headerPos], RS485_RxCount - headerPos);
                    RS485_RxCount -= headerPos;
                    headerPos = 0;
                } else {
                    // 异常情况，重置所有状态
                    RS485_RxCount = 0;
                    headerFound = false;
                    tailFound = false;
                    frameReceived = 0;
                }
            } else {
                // 没有找到帧头，清空缓冲区
                RS485_RxCount = 0;
            }
        }
        
        // 继续接收
        if (RS485_RxCount < RS485_RX_BUFFER_SIZE) {
            HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[RS485_RxCount], 1);
        } else {
            // 缓冲区已满，重置所有状态
            RS485_RxCount = 0;
            headerFound = false;
            tailFound = false;
            frameReceived = 0;
            HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
        }
    }
}

// 以下是一个可以添加的周期性检查函数，可以在主循环或定时器中调用
/**
 * @brief 周期性检查通信状态，处理可能的超时
 */
void RS485_CheckStatus(void) {
    // 检查是否接收超时
    if (headerFound && !tailFound) {
        uint32_t currentTime = HAL_GetTick();
        if (currentTime - lastReceiveTime > 2000) { // 2秒超时
            // 超时，重置接收状态
            RS485_RxCount = 0;
            headerFound = false;
            tailFound = false;
            frameReceived = 0;

            // 重新启动接收
            HAL_UART_Receive_IT(&huart2, &RS485_RxBuffer[0], 1);
        }
    }
}




void RS485_AUTO_Send(void){
	if(AUTO_SEND_SENSOR_DATA == 1)
	{
		// 开始构建响应
		uint16_t txIndex = 0;

		// 添加帧头
		for (int i = 0; i < FRAME_HEADER_SIZE; i++) {
			RS485_TxBuffer[txIndex++] = FRAME_HEADER[i];
		}

		// 添加从机地址
		RS485_TxBuffer[txIndex++] = SLAVE_ADDRESS;

		// 添加命令码
		RS485_TxBuffer[txIndex++] = CMD_GET_ALL_DATA;


		// 检查剩余空间，确保不会溢出
		if (txIndex + 25 * sizeof(float) > RS485_TX_BUFFER_SIZE) {
			// 如果空间不足，返回错误
			RS485_TxBuffer[txIndex++] = 0xFF; // 错误代码

		}

		// 获取所有传感器数据（角度+IMU1全部+IMU2全部）
		// 角度
		float angle = g_system_state.encoder1.angle;
		memcpy(&RS485_TxBuffer[txIndex], &angle, sizeof(float));
		txIndex += sizeof(float);

		// IMU1数据
		// 四元数
		float w1 = g_system_state.imu_up.quat.w;
		float x1 = g_system_state.imu_up.quat.x;
		float y1 = g_system_state.imu_up.quat.y;
		float z1 = g_system_state.imu_up.quat.z;

		memcpy(&RS485_TxBuffer[txIndex], &w1, sizeof(float));
		txIndex += sizeof(float);
		memcpy(&RS485_TxBuffer[txIndex], &x1, sizeof(float));
		txIndex += sizeof(float);
		memcpy(&RS485_TxBuffer[txIndex], &y1, sizeof(float));
		txIndex += sizeof(float);
		memcpy(&RS485_TxBuffer[txIndex], &z1, sizeof(float));
		txIndex += sizeof(float);

//		// 加速度
//		float ax1 = g_system_state.imu_up.acc.x;
//		float ay1 = g_system_state.imu_up.acc.y;
//		float az1 = g_system_state.imu_up.acc.z;
//
//		memcpy(&RS485_TxBuffer[txIndex], &ax1, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &ay1, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &az1, sizeof(float));
//		txIndex += sizeof(float);
//
//		// 角速度
//		float gx1 = g_system_state.imu_up.gyro.x;
//		float gy1 = g_system_state.imu_up.gyro.y;
//		float gz1 = g_system_state.imu_up.gyro.z;
//
//		memcpy(&RS485_TxBuffer[txIndex], &gx1, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &gy1, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &gz1, sizeof(float));
//		txIndex += sizeof(float);

//		float mx1 = g_system_state.imu_up.mag.x;
//		float my1 = g_system_state.imu_up.mag.y;
//		float mz1 = g_system_state.imu_up.mag.z;
//
//		memcpy(&RS485_TxBuffer[txIndex],&mx1,sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex],&my1,sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex],&mz1,sizeof(float));
//		txIndex += sizeof(float);

		// IMU2数据
		// 四元数
		float w2 = g_system_state.imu_down.quat.w;
		float x2 = g_system_state.imu_down.quat.x;
		float y2 = g_system_state.imu_down.quat.y;
		float z2 = g_system_state.imu_down.quat.z;

		memcpy(&RS485_TxBuffer[txIndex], &w2, sizeof(float));
		txIndex += sizeof(float);
		memcpy(&RS485_TxBuffer[txIndex], &x2, sizeof(float));
		txIndex += sizeof(float);
		memcpy(&RS485_TxBuffer[txIndex], &y2, sizeof(float));
		txIndex += sizeof(float);
		memcpy(&RS485_TxBuffer[txIndex], &z2, sizeof(float));
		txIndex += sizeof(float);

//		// 加速度
//		float ax2 = g_system_state.imu_down.acc.x;
//		float ay2 = g_system_state.imu_down.acc.y;
//		float az2 = g_system_state.imu_down.acc.z;
//
//		memcpy(&RS485_TxBuffer[txIndex], &ax2, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &ay2, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &az2, sizeof(float));
//		txIndex += sizeof(float);

//		// 角速度
//		float gx2 = g_system_state.imu_down.gyro.x;
//		float gy2 = g_system_state.imu_down.gyro.y;
//		float gz2 = g_system_state.imu_down.gyro.z;
//
//		memcpy(&RS485_TxBuffer[txIndex], &gx2, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &gy2, sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex], &gz2, sizeof(float));
//		txIndex += sizeof(float);

//		float mx2 = g_system_state.imu_down.mag.x;
//		float my2 = g_system_state.imu_down.mag.y;
//		float mz2 = g_system_state.imu_down.mag.z;
//
//		memcpy(&RS485_TxBuffer[txIndex],&mx2,sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex],&my2,sizeof(float));
//		txIndex += sizeof(float);
//		memcpy(&RS485_TxBuffer[txIndex],&mz2,sizeof(float));
//		txIndex += sizeof(float);

		 // 确保不会溢出
		if (txIndex + FRAME_TAIL_SIZE + 1 > RS485_TX_BUFFER_SIZE) {
			// 截断数据，只保留最基本的响应
			txIndex = FRAME_HEADER_SIZE + 2; // 帧头+地址+命令
			RS485_TxBuffer[txIndex++] = 0xFF; // 错误代码
		}

		// 计算校验和
		RS485_TxBuffer[txIndex] = CalculateChecksum(RS485_TxBuffer, txIndex);
		txIndex++;

		// 添加帧尾
		for (int i = 0; i < FRAME_TAIL_SIZE; i++) {
			RS485_TxBuffer[txIndex++] = FRAME_TAIL[i];
		}

		// 发送响应
		RS485_Send(RS485_TxBuffer, txIndex);
	}

}
