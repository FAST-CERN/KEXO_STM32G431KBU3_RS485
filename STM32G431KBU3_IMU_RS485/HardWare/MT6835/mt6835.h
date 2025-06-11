#ifndef MT6835_H
#define MT6835_H

#include "main.h"

// Define CS selectors for two MT6835 devices
#define MT6835_CS1          1
#define MT6835_CS2          2



void  MT6835_Init(uint8_t device);//
void  MT6835_Read_Angle(uint8_t device);//
void CSN_Low(uint8_t device);
void CSN_High(uint8_t device);

uint32_t ReadAngle_Burst_8bits(uint8_t device);//pow(2,21)返回21位绝对值角度，用8位宽
void WriteMT6835(uint16_t add,uint8_t data,uint8_t device);
uint8_t ReadMT6835(uint16_t add,uint8_t device);
void Write2EEProm(uint8_t device);//将所有更改的数据写到eeprom
void WriteZeroPoint(uint8_t device);//当前角度置零
void PrintAllConfig(uint8_t device);//打印设备所有信息
uint32_t ReadAngleInformation(uint8_t device);
uint8_t Crc_Table(uint8_t *ptr, uint8_t len);

#endif // MT6835_H
