#ifndef __BMI088_APP_H__
#define __BMI088_APP_H__

#include "main.h"
#include "math.h"
#include "i2c.h"
#include "imu.h"
#include "global_param.h"

typedef struct {
    float  acc_range;
    float  acc_bwp;
    float  acc_odr;
    float  acceleration_x;
	float  acceleration_y;
	float  acceleration_z;
	
    float  gyro_range;
    float  gyro_bwp;
    float  gyro_x;
    float  gyro_y;
	float  gyro_z;
} BMI088;

extern  BMI088  bmi0881;
extern  BMI088  bmi0882;

//typedef  struct{
//	float  acc_x;
//	float  acc_y;
//	float  acc_z;
//
//} acc;
//
//typedef  struct{
//	float  gryo_x;
//	float  gryo_y;
//	float  gryo_z;
//} gryo;

void  imu_bmi088_Init(uint8_t  add);
void imu_reset(uint8_t add) ;
void set_acc_range(uint8_t pRange,uint8_t add); 
void get_acc_range(uint8_t add);
void set_acc_bwp_odr(uint8_t pBwp, uint8_t pOdr,uint8_t add);
void get_acc_bwp_odr(uint8_t  add);
void get_accelerometer(uint8_t add);
//gyro
void set_gyro_range(uint8_t pRange, uint8_t add);
void get_gyro_range(uint8_t add) ;
void set_gyro_bwp(uint8_t pBwp, uint8_t add);
void get_gyro_bwp(uint8_t add) ;
void get_gyro(uint8_t add);

#endif


