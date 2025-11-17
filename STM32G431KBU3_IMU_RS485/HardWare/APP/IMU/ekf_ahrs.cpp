#include "ekf_ahrs.hpp"
#include <cmath>
#include <cstring>

EKF_AHRS_DS::EKF_AHRS_DS(){
	// Main EKF
    arm_mat_init_f32(&x_k_main, 7, 1, x_k_main_data);
    arm_mat_init_f32(&P_k_main, 7, 7, P_k_main_data);
    arm_mat_init_f32(&Q_main, 7, 7, Q_main_data);
    arm_mat_init_f32(&R_main, 3, 3, R_main_data);
    arm_mat_init_f32(&F_k, 7, 7, F_k_data);
    arm_mat_init_f32(&P_k_pred_main, 7, 7, P_k_pred_main_data);
    arm_mat_init_f32(&H_acc, 3, 7, H_acc_data);
    arm_mat_init_f32(&K_k_main, 7, 3, K_k_main_data);

    // Yaw KF
    arm_mat_init_f32(&x_k_yaw, 2, 1, x_k_yaw_data);
    arm_mat_init_f32(&P_k_yaw, 2, 2, P_k_yaw_data);
    arm_mat_init_f32(&Q_yaw, 2, 2, Q_yaw_data);
	arm_mat_init_f32(&R_yaw, 1, 1, R_yaw_data);
	arm_mat_init_f32(&A_yaw, 2, 2, A_yaw_data);
	arm_mat_init_f32(&P_k_pred_yaw, 2, 2, P_k_pred_yaw_data);
	arm_mat_init_f32(&H_yaw, 1, 2, H_yaw_data);
	arm_mat_init_f32(&K_k_yaw, 2, 1, K_k_yaw_data);

	// Temporary matrices
    arm_mat_init_f32(&temp_mat_7x7_1, 7, 7, temp_mat_7x7_1_data);
    arm_mat_init_f32(&temp_mat_7x7_2, 7, 7, temp_mat_7x7_2_data);

    arm_mat_init_f32(&temp_mat_3x7_1, 3, 7, temp_mat_3x7_1_data);

    arm_mat_init_f32(&temp_mat_3x3_1, 3, 3, temp_mat_3x3_1_data);
    arm_mat_init_f32(&temp_mat_3x3_2, 3, 3, temp_mat_3x3_2_data);

    arm_mat_init_f32(&temp_mat_7x3_1, 7, 3, temp_mat_7x3_1_data);
    arm_mat_init_f32(&temp_mat_7x3_2, 7, 3, temp_mat_7x3_2_data);

    arm_mat_init_f32(&temp_mat_2x2_1, 2, 2, temp_mat_2x2_1_data);
    arm_mat_init_f32(&temp_mat_2x2_2, 2, 2, temp_mat_2x2_2_data);

    arm_mat_init_f32(&temp_mat_1x2_1, 1, 2, temp_mat_1x2_1_data);
    arm_mat_init_f32(&temp_mat_2x1_1, 2, 1, temp_mat_2x1_1_data);
    arm_mat_init_f32(&temp_mat_2x1_2, 1, 1, temp_mat_2x1_2_data);

    arm_mat_init_f32(&temp_mat_1x1_1, 1, 1, temp_mat_1x1_1_data);
    arm_mat_init_f32(&temp_mat_1x1_2, 1, 1, temp_mat_1x1_2_data);

    arm_mat_init_f32(&temp_mat_7x1_1, 7, 1, temp_mat_7x1_1_data);

    // initialize Cov matrices
    memset(Q_main_data, 0, sizeof(Q_main_data));
    Q_main_data[0] = 1e-6f; Q_main_data[8] = 1e-6f; Q_main_data[16] = 1e-6f; Q_main_data[24] = 1e-6f;
    Q_main_data[32] = 1e-8f; Q_main_data[40] = 1e-8f; Q_main_data[48] = 1e-8f;

    memset(R_main_data, 0, sizeof(R_main_data));
    R_main_data[0] = 1e-3f; R_main_data[4] = 1e-3f; R_main_data[8] = 1e-3f;

    memset(Q_yaw_data, 0, sizeof(Q_yaw_data));
    Q_yaw_data[0] = 1e-6f; Q_yaw_data[3] = 1e-8f;

    R_yaw_data[0] = 1e-3f;
}

void EKF_AHRS_DS::init(float acc[3], float mag[3]) {
    // get initial quaternion from accelerometer and magnetometer data
	float roll, pitch, yaw;
    get_init_euler(acc, mag, &roll, &pitch, &yaw);
    euler2quat(roll, pitch, yaw, x_k_main_data);

    // set Main EKF initial state ------
    // set gyro bias to zero
    x_k_main_data[4] = 0.0f;
    x_k_main_data[5] = 0.0f;
    x_k_main_data[6] = 0.0f;

    // set P_k_main to identity matrix
    memset(P_k_main_data, 0, sizeof(P_k_main_data));
    for(int i=0; i<7; ++i) P_k_main_data[i*7 + i] = 1.0f;
    // -----------------------------------

    // set Yaw KF initial state ---------
    x_k_yaw_data[0] = yaw;		// yaw
    x_k_yaw_data[1] = 0.0f; 	// gyro z-bias

    // set P_k_yaw to identity matrix
    memset(P_k_yaw_data, 0, sizeof(P_k_yaw_data));
    P_k_yaw_data[0] = 1.0f; P_k_yaw_data[3] = 1.0f;
    // -----------------------------------
}

void EKF_AHRS_DS::update(float gyro[3], float acc[3], float mag[3], float dt) {
	if(is_init_ == false){
		init(acc,mag);
		is_init_ = true;
		return;
	}

	float q_prev[4] = {x_k_main_data[0], x_k_main_data[1], x_k_main_data[2], x_k_main_data[3]};
    arm_matrix_instance_f32 q_prev_mat;
	arm_mat_init_f32(&q_prev_mat, 4, 1, q_prev);

    float b_prev[3] = {x_k_main_data[4], x_k_main_data[5], x_k_main_data[6]};
    float gyro_corrected[3] = {gyro[0] - b_prev[0], gyro[1] - b_prev[1], gyro[2] - b_prev[2]};

    float hf_T = 0.5f * dt;
    float wx = hf_T*gyro_corrected[0], wy = hf_T*gyro_corrected[1], wz = hf_T*gyro_corrected[2];

    // ==================== Main EKF (pitch & roll) ====================
    float A11_data[16] = {
        1.0f,-wx,  -wy,  -wz,
		wx,   1.0f, wz,  -wy,
		wy,  -wz,   1.0f, wx,
		wz,   wy,  -wx,   1.0f};
    arm_matrix_instance_f32 A11;
    arm_mat_init_f32(&A11, 4, 4, A11_data);

    float x_pred_main_data[7];
    arm_matrix_instance_f32 q_pred_mat;
    arm_mat_init_f32(&q_pred_mat, 4, 1, x_pred_main_data);	// use x_pred_main_data[0:3] to store q_pred

    // Forward prediction
    arm_mat_mult_f32(&A11, &q_prev_mat, &q_pred_mat);	// q_pred = A11 * q_prev
    norm_quat(x_pred_main_data);						// normalize quaternion
    x_pred_main_data[4] = b_prev[0];
    x_pred_main_data[5] = b_prev[1];
    x_pred_main_data[6] = b_prev[2];

    arm_matrix_instance_f32 x_pred_main;
    arm_mat_init_f32(&x_pred_main, 7, 1, x_pred_main_data);

    // Jacobian of the process model
    memset(F_k_data, 0, sizeof(F_k_data));
    for(int i=0; i<7; ++i) F_k_data[i*7+i] = 1.0f;		// eye matrix 7x7
    // Quaternion part 4x4
    		/* 1 */			F_k_data[    1] = -wx; 	F_k_data[    2] = -wy; F_k_data[    3] = -wz;
    F_k_data[  7+0] =  wx; 			/* 1 */			F_k_data[  7+2] =  wz; F_k_data[  7+3] = -wy;
    F_k_data[2*7+0] =  wy; 	F_k_data[2*7+1] = -wz; 			/* 1 */		   F_k_data[2*7+3] =  wx;
    F_k_data[3*7+0] =  wz; 	F_k_data[3*7+1] =  wy; 	F_k_data[3*7+2] = -wx;		  /* 1 */

    // Gyro bias part 4x3
    q_prev[0] *= hf_T; q_prev[1] *= hf_T; q_prev[2] *= hf_T; q_prev[3] *= hf_T;
    F_k_data[    4] = q_prev[1]; F_k_data[    5] = q_prev[2]; F_k_data[    6] = q_prev[3];
    F_k_data[  7+4] =-q_prev[0]; F_k_data[  7+5] = q_prev[3]; F_k_data[  7+6] =-q_prev[2];
    F_k_data[2*7+4] =-q_prev[3]; F_k_data[2*7+5] =-q_prev[0]; F_k_data[2*7+6] = q_prev[1];
    F_k_data[3*7+4] = q_prev[2]; F_k_data[3*7+5] =-q_prev[1]; F_k_data[3*7+6] =-q_prev[0];

    // update the state covariance matrix P_k_main
    // P_k_pred = F_k * P_k * F_k' + Q
    arm_mat_mult_f32(&F_k, &P_k_main, &temp_mat_7x7_1);	// F_k * P_k_main = 7x7
    arm_mat_trans_f32(&F_k, &temp_mat_7x7_2);			// F_k' = 7x7
    arm_mat_mult_f32(&temp_mat_7x7_1, &temp_mat_7x7_2, &P_k_pred_main); 	// P_k_pred_main = F_k * P_k_main * F_k' = 7x7
    arm_mat_add_f32(&P_k_pred_main, &Q_main, &P_k_pred_main);				// P_k_pred_main = F_k * P_k_main * F_k' + Q_main = 7x7

    // accelerometer measurement update
    float z_acc[3] = {acc[0], acc[1], acc[2]};
    norm_v3f(z_acc);

    float q0p=x_pred_main_data[0], q1p=x_pred_main_data[1], q2p=x_pred_main_data[2], q3p=x_pred_main_data[3];

    // accelerometer measurement model
    float h_acc_data[3] = {
        2.0f*(q1p*q3p - q0p*q2p),
        2.0f*(q0p*q1p + q2p*q3p),
        q0p*q0p - q1p*q1p - q2p*q2p + q3p*q3p
    };

    // Jacobian of the measurement model H_acc
    memset(H_acc_data, 0, sizeof(H_acc_data));
    q0p *= 2.0f; q1p *= 2.0f; q2p *= 2.0f; q3p *= 2.0f; // scale by 2 for easier calculations
    H_acc_data[    0] = -q2p; H_acc_data[    1] =  q3p; H_acc_data[    2] = -q0p; H_acc_data[    3] = q1p;
    H_acc_data[  7+0] =  q1p; H_acc_data[  7+1] =  q0p; H_acc_data[  7+2] =  q3p; H_acc_data[  7+3] = q2p;
    H_acc_data[2*7+0] =  q0p; H_acc_data[2*7+1] = -q1p; H_acc_data[2*7+2] = -q2p; H_acc_data[2*7+3] = q3p;

    // K_k = P_k_pred * H' * inv(H * P_k_pred * H' + R)
    arm_mat_trans_f32(&H_acc, &temp_mat_7x3_1);							// H_acc' = 7x3
    arm_mat_mult_f32(&P_k_pred_main, &temp_mat_7x3_1, &temp_mat_7x3_2);	// P_k_pred_main * H_acc' = 7x3
    arm_mat_mult_f32(&H_acc, &P_k_pred_main, &temp_mat_3x7_1);			// H_acc * P_k_pred_main = 3x7
    arm_mat_mult_f32(&H_acc, &temp_mat_7x3_2, &temp_mat_3x3_1);			// H_acc * P_k_pred_main * H_acc' = 3x3
    arm_mat_add_f32(&temp_mat_3x3_1, &R_main, &temp_mat_3x3_2);			// P_k_pred_main * H_acc' + R_main = 3x3
    arm_mat_inverse_f32(&temp_mat_3x3_2, &temp_mat_3x3_1);				// inv(P_k_pred_main * H_acc' + R_main) = 3x3
    arm_mat_mult_f32(&temp_mat_7x3_2, &temp_mat_3x3_1, &K_k_main);		// K_k_main = P_k_pred_main * H_acc' * inv(P_k_pred_main * H_acc' + R_main) 7x3

    float y_acc_data[3] = {z_acc[0] - h_acc_data[0], z_acc[1] - h_acc_data[1], z_acc[2] - h_acc_data[2]};
    arm_matrix_instance_f32 y_acc;
    arm_mat_init_f32(&y_acc, 3, 1, y_acc_data);
    arm_mat_mult_f32(&K_k_main, &y_acc, &temp_mat_7x1_1);			// K_k * (z_acc - h_acc) = 7x1
    arm_mat_add_f32(&x_pred_main, &temp_mat_7x1_1, &x_k_main);		// x_k_main = x_pred_main + K_k * (z_acc - h_acc) = 7x1
    norm_quat(x_k_main_data);										// normalize quaternion part

    // P_k_main = (I - K_k * H) * P_k_pred
    arm_mat_mult_f32(&K_k_main, &H_acc, &temp_mat_7x7_1);			// K_k_main * H_acc = 7x7
    memset(F_k_data, 0, sizeof(F_k_data));
    for(int i=0; i<7; ++i) F_k_data[i*7+i] = 1.0f;
    arm_mat_sub_f32(&F_k, &temp_mat_7x7_1, &temp_mat_7x7_2);		// I - K_k * H_acc = 7x7
    arm_mat_mult_f32(&temp_mat_7x7_2, &P_k_pred_main, &P_k_main);	// P_k_main = (I - K_k * H_acc) * P_k_pred_main = 7x7

    // ==================== Yaw-KF ====================
    float pitch_updated, roll_updated, yaw_from_main;
    quat2euler(x_k_main_data, &roll_updated, &pitch_updated, &yaw_from_main);
    float z_yaw;
    get_init_yaw(roll_updated, pitch_updated, mag, &z_yaw);

    // --- predict ---
    float yaw_prev = x_k_yaw_data[0];
    float bz_prev = x_k_yaw_data[1];
    float yaw_pred = yaw_prev + (gyro[2] - bz_prev) * dt;
    float x_pred_yaw_data[2] = {yaw_pred, bz_prev};

    A_yaw_data[0] = 1.0f; A_yaw_data[1] = -dt;
    A_yaw_data[2] = 0.0f; A_yaw_data[3] = 1.0f;

    // P_k_pred_yaw = A_yaw * P_k_yaw * A_yaw' + Q_yaw
    arm_mat_mult_f32(&A_yaw, &P_k_yaw, &temp_mat_2x2_1);		// A_yaw * P_k = 2x2
    arm_mat_trans_f32(&A_yaw, &temp_mat_2x2_2);					// A_yaw' 2x2
    arm_mat_mult_f32(&temp_mat_2x2_1, &temp_mat_2x2_2, &P_k_pred_yaw);  // P_k_pred_yaw = A_yaw * P_k_yaw * A_yaw' = 2x2
    arm_mat_add_f32(&P_k_pred_yaw, &Q_yaw, &P_k_pred_yaw);				// P_k_pred_yaw = A_yaw * P_k_yaw * A_yaw' + Q_yaw = 2x2

    // --- update with mag ---
    H_yaw_data[0] = 1.0f; H_yaw_data[1] = 0.0f;

    // K_k_yaw = P_k_pred_yaw * H_yaw' * inv(H_yaw * P_k_pred_yaw * H_yaw' + R_yaw)
    arm_mat_trans_f32(&H_yaw, &temp_mat_2x1_1);							// H_yaw' 2x1
    arm_mat_mult_f32(&P_k_pred_yaw, &temp_mat_2x1_1, &temp_mat_2x1_2);	// P_k_pred_yaw * H_yaw' = 2x1
    arm_mat_mult_f32(&H_yaw, &temp_mat_2x1_2, &temp_mat_1x1_1);			// H_yaw * P_k_pred_yaw * H_yaw' = 1x1
    arm_mat_add_f32(&temp_mat_1x1_1, &R_yaw, &temp_mat_1x1_2);			// H_yaw * P_k_pred_yaw * H_yaw' + R_yaw = 1x1
    arm_mat_inverse_f32(&temp_mat_1x1_2, &temp_mat_1x1_1);				// inv(H_yaw * P_k_pred_yaw * H_yaw' + R_yaw) 1x1
    arm_mat_mult_f32(&temp_mat_2x1_2, &temp_mat_1x1_1, &K_k_yaw);		// K_k_yaw = P_k_pred_yaw * H_yaw' * inv(H_yaw * P_k_pred_yaw * H_yaw' + R_yaw) = 2x1

    float y_yaw = z_yaw - yaw_pred;
	while(y_yaw > PI) y_yaw -= 2*PI;
	while(y_yaw < -PI) 	y_yaw += 2*PI;

	// x_k_yaw = x_pred_yaw + K_k_yaw * y_yaw
    x_k_yaw_data[0] = x_pred_yaw_data[0] + K_k_yaw_data[0] * y_yaw;
    x_k_yaw_data[1] = x_pred_yaw_data[1] + K_k_yaw_data[1] * y_yaw;

    // P_k_yaw = (I - K_k_yaw * H_yaw) * P_k_pred_yaw
    arm_mat_mult_f32(&K_k_yaw, &H_yaw, &temp_mat_2x2_1);		// K_k_yaw * H_yaw = 2x2
    memset(A_yaw_data, 0, sizeof(A_yaw_data));
    A_yaw_data[0] = 1.0f; A_yaw_data[3] = 1.0f;					// I 2x2
    arm_mat_sub_f32(&A_yaw, &temp_mat_2x2_1, &temp_mat_2x2_1);	// I - K_k_yaw * H_yaw = 2x2
    arm_mat_mult_f32(&temp_mat_2x2_1, &P_k_pred_yaw, &P_k_yaw);	// P_k_yaw = (I - K_k_yaw * H_yaw) * P_k_pred_yaw = 2x2

    // limit gyro z-bias
    if (fabsf(x_k_yaw_data[1]) > 0.1f) {
        x_k_yaw_data[1] = copysignf(0.1f, x_k_yaw_data[1]);
    }

    // normalize yaw to [-pi, pi]
    while(x_k_yaw_data[0] > PI) x_k_yaw_data[0] -= 2*PI;
    while(x_k_yaw_data[0] < -PI) x_k_yaw_data[0] += 2*PI;
}

// todo use quat to handle system pose
void EKF_AHRS_DS::get_cur_quat(float q[4]) {
	float r,p,y;
	get_cur_euler(&r, &p, &y);
	euler2quat(r, p, y, q);
}

// Get current Euler angles (roll, pitch, yaw)/rad
void EKF_AHRS_DS::get_cur_euler(float* roll, float* pitch, float* yaw) {
    float yaw_from_main;
    quat2euler(x_k_main_data, roll, pitch, &yaw_from_main);
    *yaw = x_k_yaw_data[0];
}

// Calculate initial Euler angles (roll, pitch, yaw)/rad from accelerometer and magnetometer data
void EKF_AHRS_DS::get_init_euler(float acc[3], float mag[3], float* roll, float* pitch, float* yaw) {
	// Normalize accelerometer data
    float acc_norm[3] = {acc[0], acc[1], acc[2]};
    norm_v3f(acc_norm);

    // Caluculate pitch and roll
    arm_atan2_f32(acc_norm[1], acc_norm[2], roll);
//    arm_atan2_f32(acc_norm[0], sqrtf(acc_norm[1]*acc_norm[1] + acc_norm[2]*acc_norm[2]), pitch);
    *pitch = asinf(-acc_norm[0]);
    get_init_yaw(*roll, *pitch, mag, yaw);
}

// Calculate initial yaw from roll, pitch and magnetometer data (rad)
void EKF_AHRS_DS::get_init_yaw(float roll, float pitch, float mag[3], float* yaw) {
	// Normalize magnetometer data
    float mag_norm[3] = {mag[0], mag[1], mag[2]};
    norm_v3f(mag_norm);

    // Calculate yaw
    float mx = mag_norm[0], my = mag_norm[1], mz = mag_norm[2];
    float sr = sinf(roll);
    float cr = cosf(roll);
    float sp = sinf(pitch);
    float cp = cosf(pitch);

    float mag_nx = cp*mx + sp*sr*my + sp*cr*mz;
    float mag_ny = cr*my - sr*mz;
    arm_atan2_f32(mag_nx, mag_ny, yaw);
}

// Convert Euler angles (roll, pitch, yaw)/rad to quaternion
void EKF_AHRS_DS::euler2quat(float roll, float pitch, float yaw, float q[4]) {
    float cr = cosf(roll * 0.5f); float cp = cosf(pitch * 0.5f); float cy = cosf(yaw * 0.5f);
    float sr = sinf(roll * 0.5f); float sp = sinf(pitch * 0.5f); float sy = sinf(yaw * 0.5f);

    q[0] = cr * cp * cy + sr * sp * sy; // w
    q[1] = sr * cp * cy - cr * sp * sy; // x
    q[2] = cr * sp * cy + sr * cp * sy; // y
    q[3] = cr * cp * sy - sr * sp * cy; // z
}

// Convert quaternion to Euler angles (roll, pitch, yaw)/rad
void EKF_AHRS_DS::quat2euler(float q[4], float* roll, float* pitch, float* yaw) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float sinr_cosp = w * x + y * z;
    float cosr_cosp = 0.5f - (x * x + y * y);
    arm_atan2_f32(sinr_cosp, cosr_cosp, roll);

    float sinp = 2.0f * (w * y - z * x);
    if (fabsf(sinp) >= 1.0f)
        *pitch = copysignf(PI / 2.0f, sinp);
    else
        *pitch = asinf(sinp);

    float siny_cosp = w * z + x * y;
    float cosy_cosp = 0.5f - (y * y + z * z);
    arm_atan2_f32(siny_cosp, cosy_cosp, yaw);
}

// Normalize a 3D vector
void EKF_AHRS_DS::norm_v3f(float v[3]) {
    float norm;
    arm_sqrt_f32(v[0]*v[0] + v[1]*v[1] + v[2]*v[2], &norm);

    if (norm > 1e-6f){
        v[0] /= norm; v[1] /= norm; v[2] /= norm;
    }
}

// Normalize a quaternion
void EKF_AHRS_DS::norm_quat(float q[4]) {
    float norm;
    arm_sqrt_f32(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3], &norm);
    if (norm > 1e-6f) {
        q[0] /= norm; q[1] /= norm; q[2] /= norm; q[3] /= norm;
    }
}





