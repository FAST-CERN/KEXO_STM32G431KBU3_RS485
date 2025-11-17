/*
 * imu_icm20948_app.cpp
 *
 *  Created on: Aug 6, 2025
 *      Author: FAST_CERN
 */
#include "./imu_icm20948_app.h"

// Board includes
#include "main.h"

// delay function definition
#define _delay(x) HAL_Delay(x)

// constructor
icm20948_app::icm20948_app(uint8_t id, uint8_t bus, uint8_t addr):
	lpf_gyro_x_(ICM_20948_LPF_CFREQ, ICM_20948_SAMPLE_FREQ),
	lpf_gyro_y_(ICM_20948_LPF_CFREQ, ICM_20948_SAMPLE_FREQ),
	lpf_gyro_z_(ICM_20948_LPF_CFREQ, ICM_20948_SAMPLE_FREQ),
	maf_mag_x_(ICM_20948_MAF_WINDOW_SIZE),
	maf_mag_y_(ICM_20948_MAF_WINDOW_SIZE),
	maf_mag_z_(ICM_20948_MAF_WINDOW_SIZE){

	set_i2c(id, bus, addr);
	id_ = id;

}

// destructor
icm20948_app::~icm20948_app(){
}

bool icm20948_app::init(void){
	init_imu();

	// Initialize filters
	lpf_gyro_x_.reset();
	lpf_gyro_y_.reset();
	lpf_gyro_z_.reset();
	maf_mag_x_.reset();
	maf_mag_y_.reset();
	maf_mag_z_.reset();

	// AHRS init
	ahrs_param_init(&ahrs_param_);
	ahrs_param_.sample_freq = SMPL_FREQ;	// set sample frequency
	ahrs_param_.inv_sampfreq = SMPL_PERIOD;	// set sample period
	return true;
}

bool icm20948_app::init_imu(bool minimal){
	bool success(true),initialized(false);
	printf("[INFO] IMU ID-%d INIT START.\r\n", imu_handle_._id);

	while (!initialized){
		imu_handle_.begin(imu_handle_._i2c_bus, imu_handle_._addr);
		if (imu_handle_.status != ICM_20948_Stat_Ok) {
			printf("[INFO] IMU ID-%d Status NOT OK! ERRID : %d\r\n", imu_handle_._id, imu_handle_.status);

			static int retry_count = 0;
			if (++retry_count >= 10) {
				return false;
			}

			_delay(200);
		} else {
			initialized = true;
			printf("[INFO] IMU ID-%d Status OK!\r\n", imu_handle_._id);
		}
	}

	if(imu_handle_.startupDefault(minimal)!= ICM_20948_Stat_Ok){
		success = false;
		printf("[INFO] IMU ID-%d Default Init Failed!\r\n", imu_handle_._id);
	}
	return success;
}

void icm20948_app::loop(void){
	if(mode_ == IMU_STOP || mode_ == IMU_ERROR){
		return; // IMU is stopped, do nothing
	}

	if (!imu_data_.data_ready) {
		return; 						// No new data available
	}
	else{
		imu_data_.data_ready = false; 	// Reset data ready flag

		if(mode_ == IMU_RUN){
			imu_data_.calib();			// Calibrate IMU data

			// Apply low-pass filter to gyroscope data
			imu_data_.gyro[0] = lpf_gyro_x_.apply(imu_data_.gyro[0]);
			imu_data_.gyro[1] = lpf_gyro_y_.apply(imu_data_.gyro[1]);
			imu_data_.gyro[2] = lpf_gyro_z_.apply(imu_data_.gyro[2]);

			// cheat: dead zone for gyro data
			#ifdef ICM_20948_GYRO_CHEAT
			if(fabs(imu_data_.gyro[0]) < 0.01f) imu_data_.gyro[0] = 0.0f;
			if(fabs(imu_data_.gyro[1]) < 0.01f) imu_data_.gyro[1] = 0.0f;
			if(fabs(imu_data_.gyro[2]) < 0.01f) imu_data_.gyro[2] = 0.0f;
			#endif

			// Apply moving average filter to magnetometer data
			imu_data_.mag[0] = maf_mag_x_.apply(imu_data_.mag[0]);
			imu_data_.mag[1] = maf_mag_y_.apply(imu_data_.mag[1]);
			imu_data_.mag[2] = maf_mag_z_.apply(imu_data_.mag[2]);

			// AHRS Update Mahony
//			ahrs_update_mag_adapt(imu_data_.gyro, imu_data_.acc, imu_data_.mag, &ahrs_param_);
			ahrs_update(imu_data_.gyro, imu_data_.acc, &ahrs_param_);
			get_quat(imu_data_.quat.data);	// get quaternion data

			// AHRS Update EKF
//			ekf_ahrs_.update(imu_data_.gyro, imu_data_.acc, imu_data_.mag,SMPL_PERIOD);
//			ekf_ahrs_.get_cur_quat(imu_data_.quat.data);

			// print AHRS Result
//			if(is_print_ahrs_){
//				printf("imu_%d:%.3f,%.3f,%.3f,%.3f\r\n",imu_handle_._id,
//						imu_data_.quat.data[0],imu_data_.quat.data[1],
//						imu_data_.quat.data[2],imu_data_.quat.data[3]);
//			}
		}
	}
}

void icm20948_app::timer_cbk(void){
	if(mode_ == IMU_STOP || mode_ == IMU_ERROR){
		return; 	// IMU is stopped, do nothing
	}

	imu_handle_.getAGMT();

	imu_data_.acc[0] = imu_handle_.accX() * 0.001f;				// mg to g
	imu_data_.acc[1] = imu_handle_.accY() * 0.001f;
	imu_data_.acc[2] = imu_handle_.accZ() * 0.001f;

	imu_data_.gyro[0] = imu_handle_.gyrX() * 0.01745329252f;	// dps to rad/s
	imu_data_.gyro[1] = imu_handle_.gyrY() * 0.01745329252f;
	imu_data_.gyro[2] = imu_handle_.gyrZ() * 0.01745329252f;

	// Invert Y and Z axis for compatibility with icm20948
	imu_data_.mag[0] = imu_handle_.magX();	// uT
	imu_data_.mag[1] = -imu_handle_.magY();
	imu_data_.mag[2] = -imu_handle_.magZ();

	imu_data_.temp = imu_handle_.temp();	// ℃
	imu_data_.data_ready = true;
}

// goto IMU_RUN mode
void icm20948_app::stat_run(void){
	if(mode_ == IMU_RUN || mode_ == IMU_ERROR){
		return; 			// already in RUN mode or in ERROR mode
	}
	else if(mode_ == IMU_STOP || mode_ == IMU_CALIB){
		reset(); 			// reset IMU data
		mode_ = IMU_RUN; 	// change mode to RUN
	}
}
// goto IMU_CALIB mode
void icm20948_app::stat_calib(void){
	if(mode_ == IMU_CALIB || mode_ == IMU_ERROR){
		return; 			// already in CALIB mode or in ERROR mode
	}
	else if(mode_ == IMU_STOP || mode_ == IMU_RUN){
		reset(); 			// reset IMU data
		mode_ = IMU_CALIB; 	// change mode to CALIB
	}
}
// goto IMU_STOP mode
void icm20948_app::stat_stop(void){
	if(mode_ == IMU_STOP){
		return; 			// already in STOP mode or in ERROR mode
	}
	else if(mode_ == IMU_ERROR){
		// todo clear error state
		reset(); 			// reset IMU data
		mode_ = IMU_STOP; 	// change mode to STOP
		return;
	}
	else if(mode_ == IMU_RUN || mode_ == IMU_CALIB){
		reset(); 			// reset IMU data
		mode_ = IMU_STOP; 	// change mode to STOP
	}
}
// goto IMU_ERROR mode
void icm20948_app::stat_error(void){
	if(mode_ == IMU_ERROR){
		return; 			// already in ERROR mode
	}
	else if(mode_ == IMU_STOP || mode_ == IMU_RUN || mode_ == IMU_CALIB){
		reset(); 			// reset IMU data
		mode_ = IMU_ERROR; 	// change mode to ERROR
	}
}



void icm20948_app::reset(void){
	imu_data_.reset();

	lpf_gyro_x_.reset();
	lpf_gyro_y_.reset();
	lpf_gyro_z_.reset();
	maf_mag_x_.reset();
	maf_mag_y_.reset();
	maf_mag_z_.reset();

	mahony_reset(&ahrs_param_);
}

void icm20948_app::set_gyro_bias(float x, float y, float z) {
	imu_data_.gyro_bias[0] = x;
	imu_data_.gyro_bias[1] = y;
	imu_data_.gyro_bias[2] = z;
}

void icm20948_app::set_gyro_bias(float bias[3]) {
	imu_data_.gyro_bias[0] = bias[0];
	imu_data_.gyro_bias[1] = bias[1];
	imu_data_.gyro_bias[2] = bias[2];
}

void icm20948_app::set_acc_bias(float x, float y, float z) {
	imu_data_.acc_bias[0] = x;
	imu_data_.acc_bias[1] = y;
	imu_data_.acc_bias[2] = z;
}

void icm20948_app::set_acc_bias(float bias[3]) {
	imu_data_.acc_bias[0] = bias[0];
	imu_data_.acc_bias[1] = bias[1];
	imu_data_.acc_bias[2] = bias[2];
}

void icm20948_app::set_acc_mat(float m[3][3]) {
	for (int i = 0; i < 3; ++i) {
		for (int j = 0; j < 3; ++j) {
			imu_data_.acc_mat[i][j] = m[i][j];
		}
	}
}

void icm20948_app::set_mag_calib_hard(float x, float y, float z) {
	imu_data_.mag_calib_hard[0] = x;
	imu_data_.mag_calib_hard[1] = y;
	imu_data_.mag_calib_hard[2] = z;
}

void icm20948_app::set_mag_calib_hard(float bias[3]) {
	imu_data_.mag_calib_hard[0] = bias[0];
	imu_data_.mag_calib_hard[1] = bias[1];
	imu_data_.mag_calib_hard[2] = bias[2];
}

void icm20948_app::set_mag_calib_soft(float m[3][3]) {
	for (int i = 0; i < 3; ++i) {
		for (int j = 0; j < 3; ++j) {
			imu_data_.mag_calib_soft[i][j] = m[i][j];
		}
	}
}

void icm20948_app::print_acc(void){
	printf("[IMU]Accel:%.3f,%.3f,%.3f\r\n",
			imu_data_.acc[0], imu_data_.acc[1], imu_data_.acc[2]);
}

void icm20948_app::print_gyro(void){
	printf("[IMU]Gyro:%.3f,%.3f,%.3f\r\n",
			imu_data_.gyro[0], imu_data_.gyro[1], imu_data_.gyro[2]);
}

void icm20948_app::print_mag(void){
	printf("[IMU]Mag:%.3f,%.3f,%.3f\r\n",
			imu_data_.mag[0], imu_data_.mag[1], imu_data_.mag[2]);
}

void icm20948_app::print_temp(void){
	printf("[IMU]Temp:%.2f\r\n", imu_data_.temp);
}

void icm20948_app::print_quat(void){
	printf("[IMU]Quat:%.3f,%.3f,%.3f,%.3f\r\n",
			imu_data_.quat.data[0], imu_data_.quat.data[1],
			imu_data_.quat.data[2], imu_data_.quat.data[3]);
}

void icm20948_app::print_acc_bias(void){
	printf("[IMU]Accel Bias:%.3f,%.3f,%.3f\r\n",
			imu_data_.acc_bias[0], imu_data_.acc_bias[1], imu_data_.acc_bias[2]);
}

void icm20948_app::print_acc_mat(void){
	printf("[IMU]Accel Mat row 1:%.3f,%.3f,%.3f\r\n",
			imu_data_.acc_mat[0][0], imu_data_.acc_mat[0][1], imu_data_.acc_mat[0][2]);
	printf("[IMU]Accel Mat row 2:%.3f,%.3f,%.3f\r\n",
			imu_data_.acc_mat[1][0], imu_data_.acc_mat[1][1], imu_data_.acc_mat[1][2]);
	printf("[IMU]Accel Mat row 3:%.3f,%.3f,%.3f\r\n",
			imu_data_.acc_mat[2][0], imu_data_.acc_mat[2][1], imu_data_.acc_mat[2][2]);
}

void icm20948_app::print_gyro_bias(void){
	printf("[IMU]Gyro Bias:%.3f,%.3f,%.3f\r\n",
			imu_data_.gyro_bias[0], imu_data_.gyro_bias[1], imu_data_.gyro_bias[2]);
}

void icm20948_app::print_mag_calib_hard(void){
	printf("[IMU]Mag Hard Calib:%.3f,%.3f,%.3f\r\n",
			imu_data_.mag_calib_hard[0], imu_data_.mag_calib_hard[1], imu_data_.mag_calib_hard[2]);
}

void icm20948_app::print_mag_calib_soft(void){
	printf("[IMU]Mag Soft Calib row 1:%.3f,%.3f,%.3f\r\n",
			imu_data_.mag_calib_soft[0][0], imu_data_.mag_calib_soft[0][1], imu_data_.mag_calib_soft[0][2]);
	printf("[IMU]Mag Soft Calib row 2:%.3f,%.3f,%.3f\r\n",
			imu_data_.mag_calib_soft[1][0], imu_data_.mag_calib_soft[1][1], imu_data_.mag_calib_soft[1][2]);
	printf("[IMU]Mag Soft Calib row 3:%.3f,%.3f,%.3f\r\n",
			imu_data_.mag_calib_soft[2][0], imu_data_.mag_calib_soft[2][1], imu_data_.mag_calib_soft[2][2]);
}

void icm20948_app::get_quat(float q[4]){
	memcpy(q, ahrs_param_.ori.quaternion, sizeof(float)*4);
}

void icm20948_app::get_acc(float acc[3]){
	memcpy(acc, imu_data_.acc, sizeof(imu_data_.acc));
}

void icm20948_app::get_gyro(float gyro[3]){
	memcpy(gyro, imu_data_.gyro, sizeof(imu_data_.gyro));
}

void icm20948_app::get_mag(float mag[3]){
	memcpy(mag, imu_data_.mag, sizeof(imu_data_.mag));
}

void icm20948_app::get_acc_bias(float bias[3]){
	memcpy(bias, imu_data_.acc_bias, sizeof(imu_data_.acc_bias));
}

void icm20948_app::get_acc_mat(float m[3][3]){
	for (int i = 0; i < 3; ++i) {
		for (int j = 0; j < 3; ++j) {
			m[i][j] = imu_data_.acc_mat[i][j];
		}
	}
}

void icm20948_app::get_gyro_bias(float bias[3]){
	memcpy(bias, imu_data_.gyro_bias, sizeof(imu_data_.gyro_bias));
}

void icm20948_app::get_mag_calib_hard(float bias[3]){
	memcpy(bias, imu_data_.mag_calib_hard, sizeof(imu_data_.mag_calib_hard));
}

void icm20948_app::get_mag_calib_soft(float m[3][3]){
	for (int i = 0; i < 3; ++i) {
		for (int j = 0; j < 3; ++j) {
			m[i][j] = imu_data_.mag_calib_soft[i][j];
		}
	}
}



