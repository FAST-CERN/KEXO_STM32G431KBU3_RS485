/*
 * imu_icm_20948_app.hpp
 *
 *  Created on: Aug 6, 2025
 *      Author: FAST_CERN
 */

#ifndef APP_IMU_IMU_ICM20948_APP_H_
#define APP_IMU_IMU_ICM20948_APP_H_

#include "ICM_20948.h"
#include <mahony_ahrs.h>
#include <ekf_ahrs.hpp>
#include "./sensor_data.hpp"

#define ICM_20948_SAMPLE_FREQ 		100
#define ICM_20948_LPF_CFREQ   		15
#define ICM_20948_MAF_WINDOW_SIZE 	10

#define ICM_20948_GYRO_CHEAT


typedef enum {
	ICM_ADDR_AD0 = ICM_20948_I2C_ADDR_AD0,
	ICM_ADDR_AD1 = ICM_20948_I2C_ADDR_AD1
} ICM_20948_I2C_Addr_e;

typedef enum {
	I2C_1 = I2C_BUS_1,
	I2C_2 = I2C_BUS_2
} I2C_BUS;

typedef enum{
	IMU_RUN = 0,		// IMU is running
	IMU_STOP,			// IMU is stopped
	IMU_ERROR,			// IMU encountered an error
	IMU_CALIB,			// IMU is calibrating
}IMU_MODE;


/**
 * @class ICM20948_App
 * @brief Encapsulates all functionality for the ICM20948 IMU sensor.
 *
 * This class handles the initialization, data acquisition, processing,
 * and attitude estimation (AHRS) for the ICM20948 sensor.
 */
class icm20948_app{
public:
	icm20948_app(uint8_t id = 0, uint8_t bus = I2C_BUS_1, uint8_t addr = ICM_20948_I2C_ADDR_AD1);
    ~icm20948_app();

    bool init(void);
    void loop(void);
    void timer_cbk(void);
    void reset(void);

    // set sensor mode ----------------------------------
    void stat_run(void);		// set IMU to RUN mode
    void stat_stop(void);		// set IMU to STOP mode
    void stat_calib(void);		// set IMU to CALIB mode
    void stat_error(void);		// set IMU to ERROR mode

    // set calibration parameters -----------------------
    void set_gyro_bias(float x, float y, float z);
    void set_gyro_bias(float bias[3]);

    void set_acc_bias(float x, float y, float z);
    void set_acc_bias(float bias[3]);
    void set_acc_mat(float m[3][3]);

    void set_mag_calib_hard(float x, float y, float z);
    void set_mag_calib_hard(float bias[3]);
    void set_mag_calib_soft(float m[3][3]);

    // print sensor data -------------------------------
    void print_acc(void);			// print accelerometer data
    void print_gyro(void);			// print gyroscope data
    void print_mag(void);			// print magnetometer data
    void print_temp(void);			// print temperature data
    void print_quat(void);			// print quaternion data

    void print_acc_bias(void);		// print accelerometer bias
    void print_acc_mat(void);		// print accelerometer calibration matrix
    void print_gyro_bias(void);		// print gyroscope bias
    void print_mag_calib_hard(void);	// print magnetometer hard-iron calibration vec
    void print_mag_calib_soft(void);	// print magnetometer soft-iron calibration mat

    // get sensor data --------------------------------
    void get_quat(float q[4]);		// get quaternion data
    void get_acc(float acc[3]);		// get accelerometer data
    void get_gyro(float gyro[3]);	// get gyroscope data
    void get_mag(float mag[3]);		// get magnetometer data

    void get_acc_bias(float bias[3]);	// get accelerometer bias
    void get_acc_mat(float m[3][3]);	// get accelerometer calibration matrix
    void get_gyro_bias(float bias[3]);	// get gyroscope bias
    void get_mag_calib_hard(float bias[3]);	// get magnetometer hard-iron calibration vec
    void get_mag_calib_soft(float m[3][3]);	// get magnetometer soft-iron calibration mat

    bool is_print_ahrs_ = false;	// print AHRS result
    uint8_t id_ = 0;				// IMU ID
    IMU_MODE mode_ = IMU_RUN;		// IMU mode

private:
    using imu_handle = ICM_20948_I2C;

    void set_i2c(uint8_t id, uint8_t bus, uint8_t addr) {
    			imu_handle_._id = id;
    			imu_handle_._i2c_bus = bus;
    			imu_handle_._addr = addr;
    	}
    bool init_imu(bool minimal = false);

    imu_handle imu_handle_;
    sensor_data::imu imu_data_;
    AHRS_Param ahrs_param_;

    EKF_AHRS_DS ekf_ahrs_;	// EKF + Yaw KF AHRS
    filter::lpf::lpf_1st lpf_gyro_x_;
    filter::lpf::lpf_1st lpf_gyro_y_;
    filter::lpf::lpf_1st lpf_gyro_z_;
    filter::lpf::mov_ave maf_mag_x_;
    filter::lpf::mov_ave maf_mag_y_;
    filter::lpf::mov_ave maf_mag_z_;

    static constexpr float SMPL_FREQ = ICM_20948_SAMPLE_FREQ;		// sample frequency in Hz
    static constexpr float SMPL_PERIOD = 1.0f/ICM_20948_SAMPLE_FREQ;	// sample period in seconds
    // debug print
//    bool is_print_mag_raw_ = false;		// print raw magnetometer data
//   	bool is_print_mag_calib_ = false;	// print calibrated magnetometer data
//   	bool is_print_mag_norm_ = false;	// print normalized magnetometer data
//
//   	bool is_print_acc_calib_ = false;	// print calibrated accelerometer data
//   	bool is_print_gyro_calib_ = false;	// print calibrated gyroscope data
//   	bool is_print_temp_ = false;		// print calibrated temperature data
};
#endif /* APP_IMU_IMU_ICM20948_APP_H_ */
