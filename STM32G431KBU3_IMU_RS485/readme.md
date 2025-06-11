# STM32G431KBU3_IMU_RS485 项目说明

## 一、项目简介

本项目基于 STM32G431KBUx 微控制器，主要实现 IMU（惯性测量单元）数据采集与 RS485 通信功能。系统可用于运动控制、机器人、外骨骼等场景，实现高效、稳定的传感器数据采集与远距离总线通信。

## 二、硬件环境

- 主控芯片：STM32G431KBUx（ARM Cortex-M4）
- IMU传感器：支持多种常见 IMU（如 MPU6050、ICM20602 等）
- 通信接口：RS485 半双工
- 供电电压：3.3V/5V
- 其他：调试串口、LED 指示灯等

## 三、软件环境

- 开发环境：STM32CubeIDE / Keil MDK / IAR
- HAL库版本：STM32CubeG4
- 编译工具链：GCC/ARMCC
- 操作系统：裸机（可扩展 FreeRTOS）

## 四、目录结构

```
STM32G431KBU3_IMU_RS485/
├── Core/                // 主工程代码
│   ├── Inc/             // 头文件
│   └── Src/             // 源文件
├── Drivers/             // STM32 HAL 驱动
├── HardWare/            // 硬件抽象层（IMU、RS485、LED等）
├── Middlewares/         // 中间件（如协议栈、第三方库）
├── Startup/             // 启动文件
├── Debug/               // 调试输出
├── makefile             // GCC Makefile
├── STM32G431KBU3_IMU_RS485.ioc // CubeMX 工程文件
└── ...
```

## 五、主要功能

1. **IMU数据采集**
   - 支持多种 IMU 传感器初始化与数据读取
   - 支持加速度、角速度、温度等多轴数据采集
   - 数据滤波与校准

2. **RS485通信**
   - 半双工收发，支持多机通信
   - 通信协议帧格式自定义，支持 CRC 校验
   - 支持主从/广播模式

3. **数据处理与上传**
   - IMU 数据打包、协议封装
   - 定时/触发上传
   - 支持命令下发与参数配置

4. **系统管理**
   - LED 状态指示
   - 串口调试输出
   - 错误检测与异常处理

## 六、模块接口说明

### 1. IMU 驱动接口（`HardWare/IMU_xxx.c/h`）

```c
// 初始化 IMU
void IMU_Init(void);

// 读取 IMU 原始数据
void IMU_ReadRaw(int16_t *acc, int16_t *gyro, int16_t *temp);

// 获取校准后数据
void IMU_GetData(float *acc, float *gyro, float *temp);
```

### 2. RS485 通信接口（`HardWare/RS485.c/h`）

```c
// RS485 初始化
void RS485_Init(void);

// 发送数据
void RS485_Send(uint8_t *data, uint16_t len);

// 接收数据（中断/轮询）
uint16_t RS485_Receive(uint8_t *buf, uint16_t maxlen);

// 设置收发方向
void RS485_SetTxMode(void);
void RS485_SetRxMode(void);
```

### 3. 协议封装与解析（`APP/Protocol.c/h`）

```c
// 打包 IMU 数据帧
uint16_t Protocol_PackIMU(uint8_t *buf, const float *acc, const float *gyro, float temp);

// 解析接收到的数据帧
int Protocol_ParseFrame(const uint8_t *buf, uint16_t len, ProtocolFrame_t *frame);

// 命令处理
void Protocol_HandleCommand(const ProtocolFrame_t *frame);
```

### 4. 系统管理与调试（`APP/Sys.c/h`）

```c
// LED 控制
void LED_Set(uint8_t id, uint8_t state);

// 串口调试输出
void Debug_Printf(const char *fmt, ...);
```

## 七、功能流程与逻辑

1. **系统上电初始化**
   - 时钟、外设、IMU、RS485 初始化
   - LED 状态指示

2. **主循环/定时任务**
   - 定时采集 IMU 数据
   - 数据打包并通过 RS485 发送
   - 监听 RS485 接收，解析命令帧
   - 根据命令调整参数或回复数据

3. **异常与错误处理**
   - IMU 通信异常检测
   - RS485 超时/校验错误处理
   - 系统状态通过 LED/串口输出

## 八、使用方法

1. 使用 STM32CubeIDE 打开 `.ioc` 工程文件，生成代码并编译下载
2. 连接 IMU 传感器与 RS485 总线
3. 上电后，系统自动开始数据采集与通信
4. 可通过 RS485 主机发送命令帧，配置参数或请求数据
5. 通过串口调试口查看系统日志和状态

## 九、通信协议示例

### 数据帧格式

| 字节 | 内容         | 说明           |
|------|--------------|----------------|
| 0    | 帧头(0xAA)   | 固定           |
| 1    | 帧类型       | 数据/命令      |
| 2~N  | 数据内容     | 依类型而定     |
| N+1  | CRC 校验     | 1字节          |

### 典型命令

- 0x01：读取 IMU 数据
- 0x02：设置采样频率
- 0x03：校准 IMU
- 0x04：系统复位

## 十、常见问题与调试

- **IMU 无数据**：检查硬件连接和初始化流程
- **RS485 无法通信**：检查收发方向控制、波特率设置
- **数据异常/丢包**：检查协议帧格式和 CRC 校验
- **系统死机/复位**：检查电源和异常处理逻辑

## 十一、联系方式

如需技术支持或有建议，请联系开发团队。

---

**版权所有 © 2024**