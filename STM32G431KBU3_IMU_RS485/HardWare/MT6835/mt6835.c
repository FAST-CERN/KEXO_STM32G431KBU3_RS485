#include <stdio.h>
#include "mt6835.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"


#define READANGLECOMMAND 0xA000
#define READCOMMAND 0x3000
#define WRITECOMMAND 0x6000
#define TOEEPROMCOMMAND 0xC000
#define WRITEZEROCOMMAND 0x5000



//crc8 table X8+X2+X+1
uint8_t Crc8Table[256]=
{
0x0,0x7,0xe,0x9,0x1c,0x1b,0x12,0x15,0x38,0x3f,0x36,0x31,0x24,0x23,0x2a,0x2d,
0x70,0x77,0x7e,0x79,0x6c,0x6b,0x62,0x65,0x48,0x4f,0x46,0x41,0x54,0x53,0x5a,0x5d,
0xe0,0xe7,0xee,0xe9,0xfc,0xfb,0xf2,0xf5,0xd8,0xdf,0xd6,0xd1,0xc4,0xc3,0xca,0xcd,
0x90,0x97,0x9e,0x99,0x8c,0x8b,0x82,0x85,0xa8,0xaf,0xa6,0xa1,0xb4,0xb3,0xba,0xbd,
0xc7,0xc0,0xc9,0xce,0xdb,0xdc,0xd5,0xd2,0xff,0xf8,0xf1,0xf6,0xe3,0xe4,0xed,0xea,
0xb7,0xb0,0xb9,0xbe,0xab,0xac,0xa5,0xa2,0x8f,0x88,0x81,0x86,0x93,0x94,0x9d,0x9a,
0x27,0x20,0x29,0x2e,0x3b,0x3c,0x35,0x32,0x1f,0x18,0x11,0x16,0x3,0x4,0xd,0xa,
0x57,0x50,0x59,0x5e,0x4b,0x4c,0x45,0x42,0x6f,0x68,0x61,0x66,0x73,0x74,0x7d,0x7a,
0x89,0x8e,0x87,0x80,0x95,0x92,0x9b,0x9c,0xb1,0xb6,0xbf,0xb8,0xad,0xaa,0xa3,0xa4,
0xf9,0xfe,0xf7,0xf0,0xe5,0xe2,0xeb,0xec,0xc1,0xc6,0xcf,0xc8,0xdd,0xda,0xd3,0xd4,
0x69,0x6e,0x67,0x60,0x75,0x72,0x7b,0x7c,0x51,0x56,0x5f,0x58,0x4d,0x4a,0x43,0x44,
0x19,0x1e,0x17,0x10,0x5,0x2,0xb,0xc,0x21,0x26,0x2f,0x28,0x3d,0x3a,0x33,0x34,
0x4e,0x49,0x40,0x47,0x52,0x55,0x5c,0x5b,0x76,0x71,0x78,0x7f,0x6a,0x6d,0x64,0x63,
0x3e,0x39,0x30,0x37,0x22,0x25,0x2c,0x2b,0x6,0x1,0x8,0xf,0x1a,0x1d,0x14,0x13,
0xae,0xa9,0xa0,0xa7,0xb2,0xb5,0xbc,0xbb,0x96,0x91,0x98,0x9f,0x8a,0x8d,0x84,0x83,
0xde,0xd9,0xd0,0xd7,0xc2,0xc5,0xcc,0xcb,0xe6,0xe1,0xe8,0xef,0xfa,0xfd,0xf4,0xf3,
};
/* USER CODE END PV */


//struct __FILE
//{
//	int handle;
//};

//FILE __stdout;
//void _sys_exit(int x)
//{
//	x = x;
//}
//int fputc(int ch, FILE *f)
//{
//	while((USART1->SR&0X40)==0);
//	USART1->DR = (uint8_t) ch;
//	return ch;
//}
//#endif
/************************************************************
Function: void WriteMT6835(u16 add,u16 data)
Description:write register of MT6828
Author: Joe
Version:V0.1
Input:address data
Output: none
Return: none
History:
1.Joe 2021.04.07 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
void WriteMT6835(uint16_t add,uint8_t data,uint8_t device)
{
	uint16_t temp = 0;

	uint8_t pTxData[3]={0,0,0},pRxData[3]={0,0,0};

	temp = (add&0x0FFF)|WRITECOMMAND;
	pTxData[0] = (uint8_t)(temp>>8);
	pTxData[1] = (uint8_t)temp;
	pTxData[2] = data;
	CSN_Low(device);
	HAL_SPI_TransmitReceive(&hspi1, pTxData,pRxData,3, 0xffff);
	CSN_High(device);
}
/************************************************************
Function: Write2EEProm(void)
Description:write all changed data to eeprom
Author: Joe
Version:V0.1
Input:none
Output: none
Return: none
History:
1.Joe 2021.04.07 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
void Write2EEProm(uint8_t device)
{
	uint16_t data = 0;
	uint16_t temp = 0;

	uint8_t pTxData[3]={0,0,0},pRxData[3]={0,0,0};

//	LEDGREENOFF();//��-�̵�

	HAL_Delay(100);//д�����ݺ�����ʱ����дEEPROM��Ҫ�����Ͳ���
	//wirte to eeprom
	temp = (0x00&0x0FFF)|TOEEPROMCOMMAND;
	pTxData[0] = (uint8_t)(temp>>8);
	pTxData[1] = (uint8_t)temp;
	pTxData[2] = data;
	CSN_Low(device);
	HAL_SPI_TransmitReceive(&hspi1, pTxData,pRxData,3, 0xffff);
	CSN_High(device);
	if(0x55==pRxData[2])
	{
		printf("eeprom succss\r\n");
//		LEDGREENON();//��-�̵�
	}
	else{
		printf("eeprom error\r\n");
	}
	HAL_Delay(1000);
	HAL_Delay(1000);
	HAL_Delay(1000);
	HAL_Delay(1000);
	HAL_Delay(1000);
//	BuzzerON();//��������
	HAL_Delay(1000);
//    LEDGREENOFF();//��-�̵�
//	BuzzerOFF();//��������
}


/************************************************************
Function: WriteZeroPoint()
Description:current angle write to zero position
Author: Joe
Version:V0.1
Input:none
Output: none
Return: none
History:
1.Joe 2021.04.07 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
void WriteZeroPoint(uint8_t device)
{
	uint16_t data = 0;
	uint16_t temp = 0;
	uint8_t pTxData[3]={0,0,0},pRxData[3]={0,0,0};

//	LEDGREENOFF();//��-�̵�
	HAL_Delay(10);//д�����ݺ�����ʱ����дEEPROM��Ҫ�����Ͳ���
	//wirte to eeprom
	temp = (0x00&0x0FFF)|WRITEZEROCOMMAND;
	pTxData[0] = (uint8_t)(temp>>8);
	pTxData[1] = (uint8_t)temp;
	pTxData[2] = data;
	CSN_Low(device);
	HAL_SPI_TransmitReceive(&hspi1, pTxData,pRxData,3, 0xffff);
	CSN_High(device);
	if(0x55==pRxData[2])
	{
		printf("zero succss\r\n");
//		LEDGREENON();//��-�̵�
	}
	else{
		printf("zero error\r\n");
	}
}


/************************************************************
Function: ReadMT6835(u16 add)
Description:read one register
Author: Joe
Version:V0.1
Input:add��address of register
Output: none
Return: none
History:
1.Joe 2021.04.07 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
uint8_t ReadMT6835(uint16_t add,uint8_t device)
{
	uint8_t pTxData[3]={0,0,0},pRxData[3]={0,0,0};

	CSN_High(device);

	add=((add&0x0FFF)|READCOMMAND);
	pTxData[0]=(uint8_t)(add>>8);
	pTxData[1]=(uint8_t)(add>>0);
	pTxData[2]=(uint8_t)(add>>0);

	CSN_Low(device);
	HAL_SPI_TransmitReceive(&hspi1, pTxData,pRxData,3, 0xffff);
	CSN_High(device);

	return(pRxData[2]);
}

/************************************************************
Function:  uint32_t ReadAngle_Burst_16bits(void)
Description: ����21λ����ֵ�Ƕȣ���8λ��
Author: Joe
Version:V0.1
Input: none
Output: none
Return: int
History:
1.Joe 2021.05.25 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
uint32_t ReadAngle_Burst_8bits(uint8_t device)//pow(2,21)
{
	uint32_t angle = 0;	//READANGLECOMMAND
	uint8_t pTxData[6]={0xA0,0X03,0,0,0,0},pRxData[6]={0,0,0};

	CSN_High(device);
	CSN_Low(device);
	HAL_SPI_TransmitReceive(&hspi1, pTxData,pRxData,6, 0xffff);//SPI 8bits��84/8=10Mʱ�ӣ�����03040506��10us��F407ʱ��168MHz��
	CSN_High(device);

	angle = ((pRxData[2]<<16)|(pRxData[3]<<8)|(pRxData[4]));
	angle >>= 3;

	return(angle);
}
/************************************************************
Function:  uint32_t ReadAngle_Burst_16bits(void)
Description: ����21λ����ֵ�Ƕȣ���16λ��
Author: Joe
Version:V0.1
Input: none
Output: none
Return: int
History:
1.Joe 2021.05.25 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
//uint32_t ReadAngle_Burst_16bits(void)//pow(2,21)
//{//16bits���ݣ���8λ�ȷ����ٷ���8λ�����λ�ȷ�
//	uint32_t angle = 0;	//READANGLECOMMAND
//	uint8_t pTxData[6]={0x03,0xA0,0,0,0,0},pRxData[6]={0,0,0};
//
//	CSN_High();
//	CSN_Low();
//	HAL_SPI_TransmitReceive(&hspi1, pTxData,pRxData,3, 0xffff);//SPI 16bits��84/8=10Mʱ�ӣ�����03040506��8.5us��F407ʱ��168MHz��
//	CSN_High();//SPI 16bits��24/2=12Mʱ�ӣ�����03040506��16us��F407ʱ��48MHz��
//	//���յ�8λ�����ո�8λ�������յ���˳��Ӧ����04 03 06 05
//	angle = ((pRxData[3]<<16)|(pRxData[2]<<8)|(pRxData[5]));
//	angle >>= 3;
//
//	return(angle);
//}
/************************************************************
Function:   Crc(uint8_t *ptr, uint8_t len)
Description: X8+X2+X+1
Author: Joe
Version:V0.1
Input: none
Output: none
Return: int
History:
1.Joe 2021.05.25 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
uint8_t Crc(uint8_t *ptr, uint8_t len)
{
	uint8_t i;
	uint8_t crc=0x00;/* ����ĳ�ʼcrcֵ��Ҳ��Ž�� */

	while(len--)
	{
		crc ^= *ptr++;  /* ÿ��������Ҫ������������,������ָ����һ���� */

		for (i=8; i>0; --i)   /* ������μ�����������һ���ֽ�crcһ�� */
		{
			if (crc & 0x80)
			{
				crc = (crc << 1) ^ 0x07;////////����ʽ//�����CRC�Ǵ�����������ֵ
			}
			else
			{
				crc = (crc << 1);//�����CRC�Ǵ�����������ֵ
			}
		}
	}
	return (crc);
}


uint8_t Crc_Table(uint8_t *ptr, uint8_t len)
{
	uint8_t crc=0x00;/* ����ĳ�ʼcrcֵ��Ҳ��Ž�� */

	while(len--)
	{
		crc ^= *ptr++;  /* ÿ��������Ҫ������������,������ָ����һ���� */
		crc = Crc8Table[crc];
	}
	return (crc);
}
/************************************************************
Function: uint32_t ReadAngleInformation_Burst(void)
Description: read 6835
Author: Joe
Version:V0.1
Input: x,y,add
Output: none
Return: angle and crc
History:
1.Joe 2022.04.14 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
uint32_t ReadAngleInformation_Burst(uint8_t device)//pow(2,21)
{
	uint32_t Angle = 0;
	uint8_t pTxData[6]={0xA0,0X03,0,0,0,0},pRxData[6]={0,0,0};

	CSN_High(device);
	CSN_Low(device);
	HAL_SPI_TransmitReceive(&hspi1, pTxData,pRxData,6, 0xffff);//SPI 8bits��84/8=10Mʱ�ӣ�����03040506��10us��F407ʱ��168MHz��
	CSN_High(device);

	for(uint8_t i=0;i<4;i++)
	{
				pRxData[i]=pRxData[i+2];
	}
	if(Crc(pRxData,3)== pRxData[3])
	{
	   Angle = ((pRxData[0]<<24)|(pRxData[1]<<16)|(pRxData[2]<<8)|(pRxData[3]));
	}
	else
	{
				Angle |= pRxData[2]|0x50;//1010
	}
	return(Angle);
}
/************************************************************
Function: uint32_t ReadAngleInformation(void)
Description: read 6835
Author: Joe
Version:V0.1
Input: x,y,add
Output: none
Return: angle and crc
History:
1.Joe 2021.05.25 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
uint32_t ReadAngleInformation(uint8_t device)
{
	uint8_t MT6835Register[4] ={0,0,0,0};
	uint32_t angle = 0;

	MT6835Register[0] = ReadMT6835(0x03,device);
	MT6835Register[1] = ReadMT6835(0x04,device);
	MT6835Register[2] = ReadMT6835(0x05,device);
    MT6835Register[3] = ReadMT6835(0x06,device);
//
	angle = (( MT6835Register[3]<<24)|(MT6835Register[0]<<16)|(MT6835Register[1]<<8)|(MT6835Register[2]));
//
	if(Crc(MT6835Register,3)== MT6835Register[3]){}
//	if(Crc_Table(MT6835Register,3)== MT6835Register[3])
//	{
////		printf("%.2f\r\n",ReadAngle_Burst_8bits()*360.0/0x1fffff);
////	    printf("%.2f\r\n",((angle&0x00ffffff)>>3)*360.0/pow(2,21));
////		printf("%d\r\n",(angle&0x00ffffff)>>3);
////	    printf("%x\r\n",MT6835Register[0]);
//	}
	else
	{
	    printf("CRC Error\r\n");
	}
	return(angle);
}
/************************************************************
Function: void PrintAllConfig(void)
Description: print all configuration of MT6828
Author: Joe
Version:V0.1
Input: x,y,add
Output: none
Return: none
History:
1.Joe 2021.04.07 build this moudle
2.<author> <time> <version > <desc>
***********************************************************/
void PrintAllConfig(uint8_t device)
{
    uint16_t i=0;
	for(i=0;i<=0x154;i++)
	{
		printf("0x%x=%x\r\n",i,ReadMT6835(i,device));
	}
}
/**
   *@brief6835ģ���ʼ��
   *@param  None
   @note   	����֮ǰҪ�������ӳ٣�ģ���ϵ�֮������100ms�޷���ȡ�Ĵ���
   *
   *@retval None
   */
void  MT6835_Init(uint8_t device){
	printf("MT6835_Init\r\n");
		WriteMT6835(0x001 ,0x33,device);
	    WriteZeroPoint(device);
	    //Write2EEProm(device);
		printf("succes to write\r\n");
}
/**
   *@brief6835ģ���ȡ�Ƕ�
   *@param  None
   @note   	ֱ�ӷ�while��ӡ
   *
   *@retval None
   */
void  MT6835_Read_Angle(uint8_t device){
			printf("%.2f\r\n",ReadAngle_Burst_8bits(device)*360.0/0x1fffff);
}


// Helper functions to control CS pins for different devices
void CSN_Low(uint8_t device)
{
    if (device == MT6835_CS1) {
        HAL_GPIO_WritePin(MT6835_CS1_GPIO_Port, MT6835_CS1_Pin, GPIO_PIN_RESET);
    }
//		else if (device == MT6835_CS2) {
//        HAL_GPIO_WritePin(MT6835_CS2_GPIO_Port, MT6835_CS2_Pin, GPIO_PIN_RESET);
//    }
}

void CSN_High(uint8_t device)
{
    if (device == MT6835_CS1) {
        HAL_GPIO_WritePin(MT6835_CS1_GPIO_Port, MT6835_CS1_Pin, GPIO_PIN_SET);
    }
//		else if (device == MT6835_CS2) {
//        HAL_GPIO_WritePin(MT6835_CS2_GPIO_Port, MT6835_CS2_Pin, GPIO_PIN_SET);
//    }
}
