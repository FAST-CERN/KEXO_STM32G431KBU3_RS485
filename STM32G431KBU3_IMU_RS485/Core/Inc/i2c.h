/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.h
  * @brief   This file contains all the function prototypes for
  *          the i2c.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __I2C_H__
#define __I2C_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern I2C_HandleTypeDef hi2c1;

extern I2C_HandleTypeDef hi2c2;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_I2C1_Init(void);
void MX_I2C2_Init(void);

/* USER CODE BEGIN Prototypes */
// 多总线I2C写操作
void I2C_write_bus(uint8_t bus, uint8_t devAddr, uint8_t regAddr, uint32_t len, uint8_t *data);


// 多总线I2C读操作
void I2C_read_bus(uint8_t bus, uint8_t devAddr, uint8_t regAddr, uint32_t len, uint8_t *data) ;


// 保持原有接口的兼容性，默认使用I2C1
void I2C_write(uint8_t devAddr, uint8_t regAddr, uint32_t len, uint8_t *data) ;


void I2C_read(uint8_t devAddr, uint8_t regAddr, uint32_t len, uint8_t *data) ;
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __I2C_H__ */

