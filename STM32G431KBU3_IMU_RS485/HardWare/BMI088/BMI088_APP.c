#include  "BMI088_APP.h"


/**
 * Copyright (C) 2021 Bosch Sensortec GmbH. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
 
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>

BMI088  bmi0881;
BMI088  bmi0882;

//acc  ACC_UP;
//acc  ACC_DOWN;

//gryo GRYO_UP;
//gryo GRYO_DOWN;

extern  uint8_t   acc_flag;
extern  uint8_t   gyro_flag;

uint8_t  i2c_txbuf[10]={0};
uint8_t  i2c_rxbuf[10]={0};

IMU_Data_t  bmi088_data[IMU_COUNT];

Acc_t acc_bmi_up  = {0.0f, 0.0f, 0.0f};
Acc_t acc_bmi_down  = {0.0f, 0.0f, 0.0f};

Gryo_t gryo_bmi_up  = {0.0f, 0.0f, 0.0f};
Gryo_t gryo_bmi_down  = {0.0f, 0.0f, 0.0f};


void data_move(Acc_t* acc){


}

void  IMU_BMI088_LOOP(){
	get_accelerometer(1);
	get_gyro(1);
	get_accelerometer(2);
	get_gyro(2);
//	acc_bmi_up.x=bmi0881.acceleration_x;
//	acc_bmi_up.y=bmi0881.acceleration_y;
//	acc_bmi_up.z=bmi0881.acceleration_z;
//	acc_bmi_down.x=bmi0882.acceleration_x;
//	acc_bmi_down.y=bmi0882.acceleration_y;
//	acc_bmi_down.z=bmi0882.acceleration_z;
//
//	gryo_bmi_up.x=bmi0881.gyro_x;
//	gryo_bmi_up.y=bmi0881.gyro_y;
//	gryo_bmi_up.z=bmi0881.gyro_z;
//	gryo_bmi_down.x=bmi0882.gyro_x;
//	gryo_bmi_down.y=bmi0882.gyro_y;
//	gryo_bmi_down.z=bmi0882.gyro_z;

	bmi088_data[IMU_UP].acc=acc_bmi_up;
	bmi088_data[IMU_UP].gyro=gryo_bmi_up;
	bmi088_data[IMU_DOWN].acc=acc_bmi_down;
	bmi088_data[IMU_DOWN].gyro=gryo_bmi_down;

	set_imu_data(&bmi088_data[IMU_UP], IMU_UP);
	set_imu_data(&bmi088_data[IMU_DOWN], IMU_DOWN);
//	printf("acc_x:%f\r\n",acc_bmi_up.x);
	osDelay(4);

}


void  imu_bmi088_Init(uint8_t  add){
	BMI088 *selectedBmi088;
    if (add == 1) {
        selectedBmi088 = &bmi0881;
				
    } else if (add == 2) {
        selectedBmi088 = &bmi0882;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷��� 0
        return ;
    }	
		imu_reset(add);
		osDelay(100);
		set_acc_range(0x02,add);//??6g
		set_gyro_range(0x02,add);//��15.3m/s
		set_acc_bwp_odr(0x0a,0x0b,add);//nomal,800hz
		set_gyro_bwp(0x0a,add);//nomal
		get_acc_bwp_odr(add);
		get_acc_bwp_odr(add);
		osDelay(10);

		if(selectedBmi088->acc_bwp ==0){
			printf("BMI088_Init_Error\r\n");
	        if (add == 1) {
	            g_device_status.imu_up_init = 1;
	        } else if (add == 2) {
	            g_device_status.imu_down_init = 1;
	        }
		}else{
		printf("BMI088_Init_Success\r\n");
        if (add == 1) {
            g_device_status.imu_up_init = 1;
        } else if (add == 2) {
            g_device_status.imu_down_init = 1;
        }
		}
//	    while (!all_devices_initialized()) {
//	    	osDelay(100);
//	    }
//
//	    printf("All devices initialized, entering IMU main loop.\r\n");

}


//��ʼ֮ǰ����Ҫ��оƬ���и�λ����
void imu_reset(uint8_t add) { 
    I2C_HandleTypeDef *hi2c;
    if (add == 1) {
        hi2c = &hi2c1;
    } else if (add == 2) {
        hi2c = &hi2c2;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷���
        return;
    }

    i2c_txbuf[0] = 0x7E; 
    i2c_txbuf[1] = 0xB6; 
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 2, 1000); 
    osDelay(10);
    i2c_txbuf[0] = 0x7D; 
    i2c_txbuf[1] = 0x04; 
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 2, 1000); 
    osDelay(10);
    i2c_txbuf[0] = 0x12; 
} 
 
float calculateAccel(int16_t Accel_int16, uint8_t add) { 
    BMI088 *selectedBmi088;
		
    if (add == 1) {
        selectedBmi088 = &bmi0881;
				
    } else if (add == 2) {
        selectedBmi088 = &bmi0882;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷��� 0
        return 0;
    }

    float Accel_in_mg = (Accel_int16 / 32768.0) * 1000 * pow(2, (selectedBmi088->acc_range + 1)) * 1.5; //powΪָ������Ҫmath.h
    return Accel_in_mg; 
}
 
void set_acc_range(uint8_t pRange,uint8_t add) {
    I2C_HandleTypeDef *hi2c;
    if (add == 1) {
        hi2c = &hi2c1;
    } else if (add == 2) {
        hi2c = &hi2c2;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷���
        return;
    }
    i2c_txbuf[0] = 0x41;
    i2c_txbuf[1] = pRange;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 2, 1000);
}
 
void get_acc_range(uint8_t add) {
    BMI088 *selectedBmi088;
		I2C_HandleTypeDef *hi2c;
    if (add == 1) {
        selectedBmi088 = &bmi0881;
				hi2c = &hi2c1;
    } else if (add == 2) {
        selectedBmi088 = &bmi0882;
				hi2c = &hi2c2;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return ;
    }		
    i2c_txbuf[0] = 0x41;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    selectedBmi088->acc_range = i2c_rxbuf[0];
}
 
void set_acc_bwp_odr(uint8_t pBwp, uint8_t pOdr,uint8_t add) {
		I2C_HandleTypeDef *hi2c;
    if (add == 1) {     
				hi2c = &hi2c1;
    } else if (add == 2) {
				hi2c = &hi2c2;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return ;
    }	
    i2c_txbuf[0] = 0x40;
    i2c_txbuf[1] = ((pBwp << 4) | (pOdr & 0x0F));
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 2, 1000);
}
 
void get_acc_bwp_odr(uint8_t  add) {
    BMI088 *selectedBmi088;
		I2C_HandleTypeDef *hi2c;
    if (add == 1) {
        selectedBmi088 = &bmi0881;
				hi2c = &hi2c1;
    } else if (add == 2) {
        selectedBmi088 = &bmi0882;
				hi2c = &hi2c2;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return ;
    }		
    i2c_txbuf[0] = 0x40;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    selectedBmi088->acc_bwp = (i2c_rxbuf[0] >> 4);
    selectedBmi088->acc_odr = (i2c_rxbuf[0] & 0x0F);
}
 
void get_accelerometer(uint8_t add) {
    uint8_t acc_l = 0;
    uint8_t acc_m = 0;
    BMI088 *selectedBmi088;
    Acc_t *selectedAcc;
		I2C_HandleTypeDef *hi2c;
    if (add == 1) {
        selectedBmi088 = &bmi0881;
        selectedAcc=&acc_bmi_up;
				hi2c = &hi2c1;
    } else if (add == 2) {
        selectedBmi088 = &bmi0882;
        selectedAcc=&acc_bmi_down;
				hi2c = &hi2c2;
    } else {
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return ;
    }		
    //ACC_X
    i2c_txbuf[0] = 0x12;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    acc_l = i2c_rxbuf[0];
    i2c_txbuf[0] = 0x13;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    acc_m = i2c_rxbuf[0];
    selectedAcc->x = calculateAccel(((int16_t)(acc_m << 8) | acc_l),add);
//    selectedBmi088->acceleration_x = calculateAccel(((int16_t)(acc_m << 8) | acc_l),add);
    //ACC_Y
    i2c_txbuf[0] = 0x14;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    acc_l = i2c_rxbuf[0];
    i2c_txbuf[0] = 0x15;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    acc_m = i2c_rxbuf[0];
    selectedAcc->y = calculateAccel(((int16_t)(acc_m << 8) | acc_l),add);
  // selectedBmi088->acceleration_y = calculateAccel(((int16_t)(acc_m << 8) | acc_l),add);
    //ACC_Z
    i2c_txbuf[0] = 0x16;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    acc_l = i2c_rxbuf[0];
    i2c_txbuf[0] = 0x17;
    HAL_I2C_Master_Transmit(hi2c, 0x32, i2c_txbuf, 1, 1000);
    HAL_I2C_Master_Receive(hi2c, 0x32, i2c_rxbuf, 1, 1000);
    acc_m = i2c_rxbuf[0];
    selectedAcc->z = calculateAccel(((int16_t)(acc_m << 8) | acc_l),add);
//    selectedBmi088->acceleration_z = calculateAccel(((int16_t)(acc_m << 8) | acc_l),add);
//		if(selectedBmi088->acceleration_z  !=0){
//		acc_flag=1;
//		}else{acc_flag=0;}
}
//////////////////

void set_gyro_range(uint8_t pRange, uint8_t add) { 
    I2C_HandleTypeDef *hi2c; 
    if (add == 1) { 
        hi2c = &hi2c1; 
    } else if (add == 2) { 
        hi2c = &hi2c2; 
    } else { 
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return; 
    } 
    i2c_txbuf[0] = 0x0F; 
    i2c_txbuf[1] = pRange; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 2, 1000); 
} 
  
void get_gyro_range(uint8_t add) { 
    BMI088 *selectedBmi088; 
    I2C_HandleTypeDef *hi2c; 
    if (add == 1) { 
        selectedBmi088 = &bmi0881; 
        hi2c = &hi2c1; 
    } else if (add == 2) { 
        selectedBmi088 = &bmi0882; 
        hi2c = &hi2c2; 
    } else { 
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return; 
    } 
    i2c_txbuf[0] = 0x0F; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    selectedBmi088->gyro_range = i2c_rxbuf[0]; 
} 
  
void set_gyro_bwp(uint8_t pBwp, uint8_t add) { 
    I2C_HandleTypeDef *hi2c; 
    if (add == 1) { 
        hi2c = &hi2c1; 
    } else if (add == 2) { 
        hi2c = &hi2c2; 
    } else { 
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return; 
    } 
    i2c_txbuf[0] = 0x10; 
    i2c_txbuf[1] = pBwp; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 2, 1000); 
} 
  
void get_gyro_bwp(uint8_t add) { 
    BMI088 *selectedBmi088; 
    I2C_HandleTypeDef *hi2c; 
    if (add == 1) { 
        selectedBmi088 = &bmi0881; 
        hi2c = &hi2c1; 
    } else if (add == 2) { 
        selectedBmi088 = &bmi0882; 
        hi2c = &hi2c2; 
    } else { 
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return; 
    } 
    i2c_txbuf[0] = 0x10; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    selectedBmi088->gyro_bwp = i2c_rxbuf[0]; 
} 
  
void get_gyro(uint8_t add) { 
    uint8_t acc_l = 0; 
    uint8_t acc_m = 0; 
    //BMI088 *selectedBmi088;
    Gryo_t *selectedGryo;
    I2C_HandleTypeDef *hi2c; 
    if (add == 1) { 
       // selectedBmi088 = &bmi0881;
        selectedGryo=&gryo_bmi_up;
        hi2c = &hi2c1; 
    } else if (add == 2) { 
    	//selectedBmi088 = &bmi0882;
    	selectedGryo=&gryo_bmi_down;
        hi2c = &hi2c2; 
    } else { 
        // ���Ը���������Ӵ������߼�������򵥷��� 
        return; 
    } 
    //GYRO_X 
    i2c_txbuf[0] = 0x02; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    acc_l = i2c_rxbuf[0]; 
    i2c_txbuf[0] = 0x03; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    acc_m = i2c_rxbuf[0]; 
    selectedGryo->x = ((int16_t)(acc_m << 8) | acc_l);
//    selectedBmi088->gyro_x = ((int16_t)(acc_m << 8) | acc_l);
    //GYRO_Y 
    i2c_txbuf[0] = 0x04; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    acc_l = i2c_rxbuf[0]; 
    i2c_txbuf[0] = 0x05; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    acc_m = i2c_rxbuf[0]; 
    selectedGryo->y = ((int16_t)(acc_m << 8) | acc_l);
//    selectedBmi088->gyro_y = ((int16_t)(acc_m << 8) | acc_l);
    //GYRO_Z 
    i2c_txbuf[0] = 0x06; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    acc_l = i2c_rxbuf[0]; 
    i2c_txbuf[0] = 0x07; 
    HAL_I2C_Master_Transmit(hi2c, 0xD2, i2c_txbuf, 1, 1000); 
    HAL_I2C_Master_Receive(hi2c, 0xD2, i2c_rxbuf, 1, 1000); 
    acc_m = i2c_rxbuf[0]; 
    selectedGryo->z = ((int16_t)(acc_m << 8) | acc_l);
//    selectedBmi088->gyro_z = ((int16_t)(acc_m << 8) | acc_l);
//    if (selectedBmi088->gyro_z != 0) {
//        gyro_flag = 1;
//    } else {
//        gyro_flag = 0;
//    }
} 


