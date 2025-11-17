/*
 * ekf_ahrs.hpp
 *
 *  Created on: Aug 19, 2025
 *      Author: FAST_CERN
 */

#ifndef APP_IMU_EKF_AHRS_HPP_
#define APP_IMU_EKF_AHRS_HPP_

#include "arm_math.h"
#include <stdbool.h>

// EKF + Yaw KF : 9-Dof IMU
class EKF_AHRS_DS {
public:
	EKF_AHRS_DS();

    void init(float acc[3], float mag[3]);
    void update(float gyro[3], float acc[3], float mag[3], float dt);
    void get_cur_euler(float* roll, float* pitch, float* yaw);
    void get_cur_quat(float q[4]);


private:

    void get_init_yaw(float roll, float pitch, float mag[3], float* yaw);
    void get_init_euler(float acc[3], float mag[3], float* roll, float* pitch, float* yaw);
    void euler2quat(float roll, float pitch, float yaw, float q[4]);
    void quat2euler(float q[4], float* roll, float* pitch, float* yaw);
    void norm_v3f(float v[3]);
    void norm_quat(float q[4]);

    static constexpr float DEG_TO_RAD = PI / 180.0f;
    static constexpr float RAD_TO_DEG = 180.0f / PI;

    bool is_init_ = false;

    arm_matrix_instance_f32 x_k_main;
    float32_t x_k_main_data[7];

    arm_matrix_instance_f32 P_k_main;
    float32_t P_k_main_data[49];

    arm_matrix_instance_f32 x_k_yaw;
    float32_t x_k_yaw_data[2];

    arm_matrix_instance_f32 P_k_yaw;
    float32_t P_k_yaw_data[4];

    arm_matrix_instance_f32 Q_main;
    float32_t Q_main_data[49];

    arm_matrix_instance_f32 R_main;
    float32_t R_main_data[9];

    arm_matrix_instance_f32 Q_yaw;
    float32_t Q_yaw_data[4];

    arm_matrix_instance_f32 R_yaw;
    float32_t R_yaw_data[1];

    arm_matrix_instance_f32 F_k;
    float32_t F_k_data[49];

    arm_matrix_instance_f32 P_k_pred_main;
    float32_t P_k_pred_main_data[49];

    arm_matrix_instance_f32 H_acc;
    float32_t H_acc_data[21];

    arm_matrix_instance_f32 K_k_main;
    float32_t K_k_main_data[21];

    arm_matrix_instance_f32 A_yaw;
    float32_t A_yaw_data[4];

    arm_matrix_instance_f32 P_k_pred_yaw;
    float32_t P_k_pred_yaw_data[4];

    arm_matrix_instance_f32 H_yaw;
    float32_t H_yaw_data[2];

    arm_matrix_instance_f32 K_k_yaw;
    float32_t K_k_yaw_data[2];

    float32_t temp_mat_7x7_1_data[49], temp_mat_7x7_2_data[49];
    arm_matrix_instance_f32 temp_mat_7x7_1, temp_mat_7x7_2;

    float32_t temp_mat_3x7_1_data[21];
    arm_matrix_instance_f32 temp_mat_3x7_1;

    float32_t temp_mat_3x3_1_data[9], temp_mat_3x3_2_data[9];
    arm_matrix_instance_f32 temp_mat_3x3_1, temp_mat_3x3_2;

    float32_t temp_mat_7x3_1_data[21],temp_mat_7x3_2_data[21];
    arm_matrix_instance_f32 temp_mat_7x3_1,temp_mat_7x3_2;

    float32_t temp_mat_2x2_1_data[4],temp_mat_2x2_2_data[4];
    arm_matrix_instance_f32 temp_mat_2x2_1,temp_mat_2x2_2;

    float32_t temp_mat_1x2_1_data[2];
    arm_matrix_instance_f32 temp_mat_1x2_1;

    float32_t temp_mat_1x1_1_data[1], temp_mat_1x1_2_data[1];
    arm_matrix_instance_f32 temp_mat_1x1_1, temp_mat_1x1_2;

    float32_t temp_mat_2x1_1_data[2],temp_mat_2x1_2_data[2];
    arm_matrix_instance_f32 temp_mat_2x1_1,temp_mat_2x1_2;

    float32_t temp_mat_7x1_1_data[7];
    arm_matrix_instance_f32 temp_mat_7x1_1;
};

#endif	// APP_IMU_EKF_AHRS_HPP_
