/*
 * imu_task.h
 *
 *  Created on: Aug 5, 2025
 *      Author: fast_cern
 */

#ifndef APP_IMU_IMU_TASK_H_
#define APP_IMU_IMU_TASK_H_

#include "main.h"
#include <stdbool.h>

#define IMU_TIMER_TICKS 20	// IMU Timer Ticks in ms
#define IMU_SAMPLE_FREQ 50	// IMU Sample Frequency in Hz
#define IMU_GYRO_CHEAT		// IMU Gyro Cheat Mode

#define IMU_VERI_CODE 	(uint32_t)0x12345678	// IMU Verification Code

// C wrappers for C++ functions
#ifdef __cplusplus
extern "C" {
#endif

extern uint8_t imu_load_calib_flag;
extern uint8_t imu_set_run_flag;
extern uint8_t imu_set_stop_flag;
extern uint8_t imu_set_calib_flag;


void imu_task_init(void);
void imu_task_loop(void);

void imu_cbk_timer(void);
void imu_write_calib(void);

void imu_stat_run(void);
void imu_stat_stop(void);
void imu_stat_calib(void);

bool imu_is_calib(void);
bool imu_is_run(void);
bool imu_is_stop(void);

//void imu_cbk_timer(void);
void imu_set_acc_bias(uint8_t imu_id, float acc_bias[3]);
void imu_set_gyro_bias(uint8_t imu_id, float gyro_bias[3]);
void imu_set_mag_bias(uint8_t imu_id, float mag_bias[3]);

void imu_set_acc_mat(uint8_t imu_id, float acc_mat[3][3]);
void imu_set_mag_mat(uint8_t imu_id, float gyro_mat[3][3]);

#ifdef __cplusplus
}

#endif


#endif /* APP_IMU_IMU_TASK_H_ */
