/*
 * imu_task.cpp
 *
 *  Created on: Aug 5, 2025
 *      Author: fast_cern
 */
//
#include "global_param.h"
#include "flash.h"

// IMU Application
#include <./imu_icm20948_app.h>
#include <./imu_task.h>
#include <stdio.h>

uint32_t imu_veri_code = IMU_VERI_CODE;	// IMU Verification Code

uint8_t imu_load_calib_flag = 0;
uint8_t imu_set_run_flag 	= 0;	// IMU Set Run Flag
uint8_t imu_set_stop_flag 	= 0;	// IMU Set Stop Flag
uint8_t imu_set_calib_flag 	= 0;	// IMU Set Calib Flag

icm20948_app imu_00(0,I2C_1,ICM_ADDR_AD1);
icm20948_app imu_01(1,I2C_2,ICM_ADDR_AD1);
uint32_t imu_00_calib_data[28];		// ((3+3+3)+(9+9)+1) = 28 words
uint32_t imu_01_calib_data[28];
uint64_t imu_calib_data[28];		// 28 d-words for two IMUs
// 存储顺序： acc(bias)-gyro(bias)-mag(bias)-acc(mat)-mag(mat)

// ======================================================================================
// ======================================================================================
// USER CODE BEGIN

void imu_load_calib(icm20948_app* imu_h, float* buff, uint32_t offset);


/**
 * @brief 初始化IMU任务
 *
 * 该函数执行以下操作：
 * 1. 初始化BMI088 IMU传感器
 * 2. 初始化ICM20948 IMU传感器
 * 3. 启动定时器周期读取IMU数据
 *
 * @note 定时器周期10ms
 */
void imu_task_init(void){
	imu_00.init();
	imu_01.init();

//	 // Write IMU calibration data to flash
//	 //	 ---------------- IMU-00 -------------------
//	float imu_00_acc_bias[3] = {-0.004534, -0.014097, 0.018935};
//	float imu_00_gyro_bias[3] = {-0.004453, -0.004488, 0.005314};
//	float imu_00_mag_bias[3] = {44.464260, 5.555623,  12.983109};
//	float imu_00_acc_calibM[3][3] = {
//		{1.0000,-0.0250,0.0033},
//		{0.0265,0.9998,0.0018},
//		{-0.0003,0.0024,0.9876}
//	};
//	float imu_00_mag_calibM[3][3] = {
//		{0.0241,0.00016627,-0.000068},
//		{0.0000,0.0233,0.0000},
//		{0.0000,0.0000,0.0237}
//	};
//
//	memcpy(&imu_00_calib_data[0], &imu_00_acc_bias[0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[3], &imu_00_gyro_bias[0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[6], &imu_00_mag_bias[0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[9], &imu_00_acc_calibM[0][0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[12], &imu_00_acc_calibM[1][0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[15], &imu_00_acc_calibM[2][0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[18], &imu_00_mag_calibM[0][0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[21], &imu_00_mag_calibM[1][0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[24], &imu_00_mag_calibM[2][0], sizeof(float)*3);
//	memcpy(&imu_00_calib_data[27], &imu_veri_code, sizeof(uint32_t));
//
//	for (int i = 0; i < 14; i++) {
//		imu_calib_data[i] = (uint64_t)imu_00_calib_data[2*i+1] << 32 | (uint64_t)imu_00_calib_data[2*i];
//		printf("[IMU-00] Calib Data[%02d]: %08X%08X\r\n", i,
//				(uint32_t)(imu_calib_data[i]>>32), (uint32_t)imu_calib_data[i]);
//	}
//
//	float imu_01_acc_bias[3] = {-0.000089, -0.022148, 0.042260};
//	float imu_01_gyro_bias[3] = {0.011335, 0.006259, -0.002659};
//	float imu_01_mag_bias[3] = {13.429342, -1.977508, -53.927994};
//	float imu_01_acc_calibM[3][3] = {
//		{1.0009,-0.0040,0.0021},
//		{0.0025, 0.9989,-0.0008},
//		{-0.0008,0.0060,0.9876}
//	};
//	float imu_01_mag_calibM[3][3] = {
//		{0.0251,0.00082371,-0.00044718},
//		{0.0000,0.0240,-0.00046},
//		{0.0000,0.0000,0.0242}
//	};
//
//	memcpy(&imu_01_calib_data[0], &imu_01_acc_bias[0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[3], &imu_01_gyro_bias[0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[6], &imu_01_mag_bias[0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[9], &imu_01_acc_calibM[0][0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[12], &imu_01_acc_calibM[1][0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[15], &imu_01_acc_calibM[2][0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[18], &imu_01_mag_calibM[0][0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[21], &imu_01_mag_calibM[1][0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[24], &imu_01_mag_calibM[2][0], sizeof(float)*3);
//	memcpy(&imu_01_calib_data[27], &imu_veri_code, sizeof(uint32_t));
//
//	for (int i = 0; i < 14; i++) {
//		imu_calib_data[i+14] = (uint64_t)imu_01_calib_data[2*i+1] << 32 | (uint64_t)imu_01_calib_data[2*i];
//		printf("[IMU-01] Calib Data[%02d]: %08X%08X\r\n", i,
//				(uint32_t)(imu_calib_data[i+14]>>32),(uint32_t)imu_calib_data[i+14]);
//	}
//
//	// Write to flash
//	flash_write(FLASH_IMU_CALIB_ADDR,imu_calib_data,28);

	// Read IMU calibration data from flash
	uint32_t imu_calib_buff[56];
	float imu_calib_float_buff[56];
	flash_read_word(FLASH_IMU_CALIB_ADDR, imu_calib_buff, 56);
	memcpy(imu_calib_float_buff,imu_calib_buff, sizeof(uint32_t)*56);

	imu_load_calib(&imu_00, imu_calib_float_buff, 0);
	imu_load_calib(&imu_01, imu_calib_float_buff, 28);

//	imu_00.print_acc_bias();
//	imu_00.print_gyro_bias();
//	imu_00.print_mag_calib_hard();
//	imu_00.print_acc_mat();
//	imu_00.print_mag_calib_soft();
//
//	imu_01.print_acc_bias();
//	imu_01.print_gyro_bias();
//	imu_01.print_mag_calib_hard();
//	imu_01.print_acc_mat();
//	imu_01.print_mag_calib_soft();

	// set global system state
	g_device_status.imu_up_init = true;
	g_device_status.imu_down_init = true;
}


void imu_cbk_timer(void){
	imu_00.timer_cbk();
	imu_01.timer_cbk();

	// Update global system state with IMU data
	float acc[3], gyro[3],mag[3];
	imu_00.get_acc(acc);
	g_system_state.imu_up.acc.x = acc[0];
	g_system_state.imu_up.acc.y = acc[1];
	g_system_state.imu_up.acc.z = acc[2];

	imu_00.get_gyro(gyro);
	g_system_state.imu_up.gyro.x = gyro[0];
	g_system_state.imu_up.gyro.y = gyro[1];
	g_system_state.imu_up.gyro.z = gyro[2];

	imu_00.get_mag(mag);
	g_system_state.imu_up.mag.x = mag[0];
	g_system_state.imu_up.mag.y = mag[1];
	g_system_state.imu_up.mag.z = mag[2];

	imu_01.get_acc(acc);
	g_system_state.imu_down.acc.x = acc[0];
	g_system_state.imu_down.acc.y = acc[1];
	g_system_state.imu_down.acc.z = acc[2];

	imu_01.get_gyro(gyro);
	g_system_state.imu_down.gyro.x = gyro[0];
	g_system_state.imu_down.gyro.y = gyro[1];
	g_system_state.imu_down.gyro.z = gyro[2];

	imu_01.get_mag(mag);
	g_system_state.imu_down.mag.x = mag[0];
	g_system_state.imu_down.mag.y = mag[1];
	g_system_state.imu_down.mag.z = mag[2];
}

void imu_task_loop(void){
	imu_00.loop();
	imu_01.loop();

	// Update global system state with IMU data
	float q[4];
	imu_00.get_quat(q);
	g_system_state.imu_up.quat.w = q[0];
	g_system_state.imu_up.quat.x = q[1];
	g_system_state.imu_up.quat.y = q[2];
	g_system_state.imu_up.quat.z = q[3];

//	printf("[IMU]Quat:%.3f,%.3f,%.3f,%.3f\r\n",q[0],q[1],q[2],q[3]);

	imu_01.get_quat(q);
	g_system_state.imu_down.quat.w = q[0];
	g_system_state.imu_down.quat.x = q[1];
	g_system_state.imu_down.quat.y = q[2];
	g_system_state.imu_down.quat.z = q[3];

//	imu_00.print_mag();
//	imu_01.print_mag();

//	imu_00.print_quat();
//	imu_01.print_quat();

//	printf("IMU-%02d Status: %02d\r\n", imu_00.id_, imu_00.mode_);
//	printf("IMU-%02d Status: %02d\r\n", imu_01.id_, imu_01.mode_);
}

void imu_write_calib(void){
	imu_stat_stop();	// Stop IMU before writing calibration data

	// ---------------- IMU-00 -------------------
	float imu_00_acc_bias[3];
	float imu_00_gyro_bias[3];
	float imu_00_mag_bias[3];
	float imu_00_acc_calibM[3][3];
	float imu_00_mag_calibM[3][3];
	imu_00.get_acc_bias(imu_00_acc_bias);
	imu_00.get_gyro_bias(imu_00_gyro_bias);
	imu_00.get_mag_calib_hard(imu_00_mag_bias);
	imu_00.get_acc_mat(imu_00_acc_calibM);
	imu_00.get_mag_calib_soft(imu_00_mag_calibM);

	memcpy(&imu_00_calib_data[0],  &imu_00_acc_bias[0], 	 sizeof(float)*3);
	memcpy(&imu_00_calib_data[3],  &imu_00_gyro_bias[0], 	 sizeof(float)*3);
	memcpy(&imu_00_calib_data[6],  &imu_00_mag_bias[0], 	 sizeof(float)*3);
	memcpy(&imu_00_calib_data[9],  &imu_00_acc_calibM[0][0], sizeof(float)*3);
	memcpy(&imu_00_calib_data[12], &imu_00_acc_calibM[1][0], sizeof(float)*3);
	memcpy(&imu_00_calib_data[15], &imu_00_acc_calibM[2][0], sizeof(float)*3);
	memcpy(&imu_00_calib_data[18], &imu_00_mag_calibM[0][0], sizeof(float)*3);
	memcpy(&imu_00_calib_data[21], &imu_00_mag_calibM[1][0], sizeof(float)*3);
	memcpy(&imu_00_calib_data[24], &imu_00_mag_calibM[2][0], sizeof(float)*3);
	memcpy(&imu_00_calib_data[27], &imu_veri_code, sizeof(uint32_t));

	for (int i = 0; i < 14; i++) {
		imu_calib_data[i] = (uint64_t)imu_00_calib_data[2*i+1] << 32 | (uint64_t)imu_00_calib_data[2*i];
//		printf("[IMU-00] Calib Data[%02d]: %08X%08X\r\n", i,
//				(uint32_t)(imu_calib_data[i]>>32), (uint32_t)imu_calib_data[i]);
	}

	float imu_01_acc_bias[3];
	float imu_01_gyro_bias[3];
	float imu_01_mag_bias[3];
	float imu_01_acc_calibM[3][3];
	float imu_01_mag_calibM[3][3];
	imu_01.get_acc_bias(imu_01_acc_bias);
	imu_01.get_gyro_bias(imu_01_gyro_bias);
	imu_01.get_mag_calib_hard(imu_01_mag_bias);
	imu_01.get_acc_mat(imu_01_acc_calibM);
	imu_01.get_mag_calib_soft(imu_01_mag_calibM);

	memcpy(&imu_01_calib_data[0],  &imu_01_acc_bias[0], 	 sizeof(float)*3);
	memcpy(&imu_01_calib_data[3],  &imu_01_gyro_bias[0], 	 sizeof(float)*3);
	memcpy(&imu_01_calib_data[6],  &imu_01_mag_bias[0], 	 sizeof(float)*3);
	memcpy(&imu_01_calib_data[9],  &imu_01_acc_calibM[0][0], sizeof(float)*3);
	memcpy(&imu_01_calib_data[12], &imu_01_acc_calibM[1][0], sizeof(float)*3);
	memcpy(&imu_01_calib_data[15], &imu_01_acc_calibM[2][0], sizeof(float)*3);
	memcpy(&imu_01_calib_data[18], &imu_01_mag_calibM[0][0], sizeof(float)*3);
	memcpy(&imu_01_calib_data[21], &imu_01_mag_calibM[1][0], sizeof(float)*3);
	memcpy(&imu_01_calib_data[24], &imu_01_mag_calibM[2][0], sizeof(float)*3);
	memcpy(&imu_01_calib_data[27], &imu_veri_code, sizeof(uint32_t));

	for (int i = 0; i < 14; i++) {
		imu_calib_data[i+14] = (uint64_t)imu_01_calib_data[2*i+1] << 32 | (uint64_t)imu_01_calib_data[2*i];
//		printf("[IMU-01] Calib Data[%02d]: %08X%08X\r\n", i,
//				(uint32_t)(imu_calib_data[i+14]>>32),(uint32_t)imu_calib_data[i+14]);
	}

	// Write to flash
	if(flash_write(FLASH_IMU_CALIB_ADDR,imu_calib_data,28) == HAL_OK){
		printf("[IMU]Calibration data written to flash successfully.\r\n");

	}
	// Restart IMU after writing calibration data
	imu_stat_run();
}

void imu_stat_calib(void){
	imu_00.stat_calib();
	imu_01.stat_calib();

	if(imu_is_calib()){
			printf("[IMU]Set to CALIB mode.\r\n");
	}
	else{
		char error_msg[64] = "[IMU]Set to CALIB mode failed!";
		memcpy(g_device_status.error_message,error_msg, sizeof(error_msg));
	}
}

void imu_stat_run(void){
	imu_00.stat_run();
	imu_01.stat_run();

	if(imu_is_run()){
		printf("[IMU]Set to RUN mode.\r\n");
	}
	else{
		char error_msg[64] = "[IMU]Set to RUN mode failed!";
		memcpy(g_device_status.error_message,error_msg, sizeof(error_msg));
	}
}

void imu_stat_stop(void){
	imu_00.stat_stop();
	imu_01.stat_stop();

	if(imu_is_stop()){
		printf("[IMU]Set to STOP mode.\r\n");
	}
	else{
		char error_msg[64] = "[IMU]Set to STOP mode failed!";
		memcpy(g_device_status.error_message,error_msg, sizeof(error_msg));
	}
}

bool imu_is_calib(void){
	if(imu_00.mode_ == IMU_CALIB && imu_01.mode_ == IMU_CALIB){
		return true;
	}else{
		return false;
	}
}

bool imu_is_run(void){
	if(imu_00.mode_ == IMU_RUN && imu_01.mode_ == IMU_RUN){
		return true;
	}else{
		return false;
	}
}

bool imu_is_stop(void){
	if(imu_00.mode_ == IMU_STOP && imu_01.mode_ == IMU_STOP){
		return true;
	}else{
		return false;
	}
}


void imu_set_acc_bias(uint8_t imu_id, float acc_bias[3]){
	if(imu_id == 0){
		imu_00.set_acc_bias(acc_bias);
	}else if(imu_id == 1){
		imu_01.set_acc_bias(acc_bias);
	}
}

void imu_set_gyro_bias(uint8_t imu_id, float gyro_bias[3]){
	if(imu_id == 0){
		imu_00.set_gyro_bias(gyro_bias);
	}else if(imu_id == 1){
		imu_01.set_gyro_bias(gyro_bias);
	}
}

void imu_set_mag_bias(uint8_t imu_id, float mag_bias[3]){
	if(imu_id == 0){
		imu_00.set_mag_calib_hard(mag_bias);
	}else if(imu_id == 1){
		imu_01.set_mag_calib_hard(mag_bias);
	}
}

void imu_set_acc_mat(uint8_t imu_id, float acc_mat[3][3]){
	if(imu_id == 0){
		imu_00.set_acc_mat(acc_mat);
	}else if(imu_id == 1){
		imu_01.set_acc_mat(acc_mat);
	}
}

void imu_set_mag_mat(uint8_t imu_id, float mag_mat[3][3]){
	if(imu_id == 0){
		imu_00.set_mag_calib_soft(mag_mat);
	}else if(imu_id == 1){
		imu_01.set_mag_calib_soft(mag_mat);
	}
}

void imu_load_calib(icm20948_app* imu_h, float* buff, uint32_t offset){
	float imu_acc_bias[3];		// 加速度计偏置
	float imu_gyro_bias[3];     // 陀螺仪偏置
	float imu_mag_bias[3];		// 磁力计硬磁向量
	float imu_acc_calibM[3][3];	// 加速度计校正矩阵
	float imu_mag_calibM[3][3];	// 磁力计软磁矩阵

	uint32_t verify_code;
	uint32_t start_idx = offset;
//	uint64_t temp = 0;

	memcpy(&verify_code		,&buff[start_idx+27], sizeof(uint32_t));
	if(verify_code != IMU_VERI_CODE){
		printf("[IMU] Calibration data verify code error! Expected: %08X, Got: %08X\r\n",
				IMU_VERI_CODE, verify_code);
		return;
	}

	memcpy(imu_acc_bias,	 &buff[start_idx], 	  sizeof(float)*3);
	memcpy(imu_gyro_bias,	 &buff[start_idx+3],  sizeof(float)*3);
	memcpy(imu_mag_bias,	 &buff[start_idx+6],  sizeof(float)*3);
	memcpy(imu_acc_calibM[0],&buff[start_idx+9],  sizeof(float)*3);
	memcpy(imu_acc_calibM[1],&buff[start_idx+12], sizeof(float)*3);
	memcpy(imu_acc_calibM[2],&buff[start_idx+15], sizeof(float)*3);
	memcpy(imu_mag_calibM[0],&buff[start_idx+18], sizeof(float)*3);
	memcpy(imu_mag_calibM[1],&buff[start_idx+21], sizeof(float)*3);
	memcpy(imu_mag_calibM[2],&buff[start_idx+24], sizeof(float)*3);

	// calculate verify code
//	temp += buff[start_idx];
//	temp += buff[start_idx+3];
//	temp += buff[start_idx+6];
//	temp += buff[start_idx+9];

	imu_h->set_acc_bias(imu_acc_bias);
	imu_h->set_gyro_bias(imu_gyro_bias);
	imu_h->set_mag_calib_hard(imu_mag_bias);
	imu_h->set_acc_mat(imu_acc_calibM);
	imu_h->set_mag_calib_soft(imu_mag_calibM);

	printf("[IMU] Calibration data loaded for IMU-%d\r\n", imu_h->id_);
}



//void imu_get_vericode(){
//
//
//}



