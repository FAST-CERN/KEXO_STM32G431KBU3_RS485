#include "main.h"
#include "../Inc/imu.h"
#include <stdio.h>
#include "../Inc/ICM_20948.h"
#include "../Inc/ICM_20948_C.h"
#include "../Inc/ICM_20948_REGISTERS.h"
#include "../Inc/AK09916_REGISTERS.h"
#include <cstring>
#include "global_param.h"


ICM_20948_I2C IMU_UP_I2C;
ICM_20948_I2C IMU_DOWN_I2C;

Quaternion_t quat_up;
Quaternion_t quat_down;

Acc_t acc_up  = {0.0f, 0.0f, 0.0f};
Acc_t acc_down  = {0.0f, 0.0f, 0.0f};

Gryo_t gryo_up  = {0.0f, 0.0f, 0.0f};
Gryo_t gryo_down  = {0.0f, 0.0f, 0.0f};

Meg_t meg_up  = {0.0f, 0.0f, 0.0f};
Meg_t meg_down  = {0.0f, 0.0f, 0.0f};


IMU_Data_t imu_data[IMU_COUNT];


void updateIMUStatus(const char* imuName, bool status) {
    if (strcmp(imuName, "IMU_UP") == 0) {
        g_device_status.imu_up_init = status;
    } else if (strcmp(imuName, "IMU_DOWN") == 0) {
        g_device_status.imu_down_init = status;
    }
}



bool initializeIMU(ICM_20948_I2C& imu, uint8_t i2cBus, uint8_t i2cAddress, const char* imuName) {
    bool initialized = false;
    bool success = true;

    printf("%s INIT START\r\n", imuName);

    while (!initialized) {
        imu.begin(i2cBus, i2cAddress);
        if (imu.status != ICM_20948_Stat_Ok) {
            printf("%s Status NOT OK! ERRID : %d\r\n", imuName, imu.status);

            // ��¼����ȫ��״̬
            snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                    "%s initialization failed. Status: %d, Bus: %d, Addr: 0x%x",
                    imuName, imu.status, i2cBus, i2cAddress);

            static int retry_count = 0;
            if (++retry_count >= 10) {
                updateIMUStatus(imuName, false);
                return false;
            }
			HAL_Delay(200);
        } else {
            initialized = true;
            printf("%s Status OK!\r\n", imuName);
        }
    }

    if (imu.initializeDMP() != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s DMP initialization failed", imuName);
    }
    osDelay(2);

    if (imu.enableDMPSensor(INV_ICM20948_SENSOR_RAW_GYROSCOPE) != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to enable Game Rotation Vector sensor", imuName);
    }
    osDelay(2);

    if (imu.enableDMPSensor(INV_ICM20948_SENSOR_RAW_ACCELEROMETER) != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to enable Game Rotation Vector sensor", imuName);
    }
    osDelay(2);

    if (imu.enableDMPSensor(INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR) != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to enable Game Rotation Vector sensor", imuName);
    }
    osDelay(2);

    if (imu.setDMPODRrate(DMP_ODR_Reg_Quat6, -2) != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to set DMP ODR rate", imuName);
    }
    osDelay(2);
    if (imu.setDMPODRrate(DMP_ODR_Reg_Accel, -2) != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to set DMP ODR rate", imuName);
    }
    osDelay(2);
    if (imu.setDMPODRrate(DMP_ODR_Reg_Gyro, -2) != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to set DMP ODR rate", imuName);
    }
    osDelay(2);

    if (imu.enableFIFO() != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to enable FIFO", imuName);
    }
    osDelay(2);

    if (imu.enableDMP() != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to enable DMP", imuName);
    }
    osDelay(2);

    if (imu.resetDMP() != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to reset DMP", imuName);
    }
    osDelay(2);

    if (imu.resetFIFO() != ICM_20948_Stat_Ok) {
        success = false;
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                "%s failed to reset FIFO", imuName);
    }
    osDelay(2);

    if (success) {
        printf("%s DMP INIT OK!\r\n", imuName);
    } else {
        printf("%s DMP INIT FAILED!\r\n", imuName);
    }

    updateIMUStatus(imuName, success);

    return success;
}




bool readQuaternionFromDMP(ICM_20948_I2C* imu, Quaternion_t* quaternion, Acc_t* acc, Gryo_t* gryo, Meg_t* meg) {
    icm_20948_DMP_data_t dmpData;

    ICM_20948_Status_e result = imu->readDMPdataFromFIFO(&dmpData);

    if ((result == ICM_20948_Stat_Ok) || (result == ICM_20948_Stat_FIFOMoreDataAvail)) {

        if ((dmpData.header & DMP_header_bitmap_Quat6) > 0) {


				double q0, q1, q2, q3;
				q1 = ((double)dmpData.Quat6.Data.Q1) / 1073741824.0; // Convert to double. Divide by 2^30
				q2 = ((double)dmpData.Quat6.Data.Q2) / 1073741824.0; // Convert to double. Divide by 2^30
				q3 = ((double)dmpData.Quat6.Data.Q3) / 1073741824.0; // Convert to double. Divide by 2^30
				q0 = 0; //sqrt(1.0 - ((q1 * q1) + (q2 * q2) + (q3 * q3)));

				quaternion->w = q0;
				quaternion->x = q1;
				quaternion->y = q2;
				quaternion->z = q3;

//				quaternion->w = 0;
//				quaternion->x = 0;
//				quaternion->y = 0;
//				quaternion->z = 0;

				if ((dmpData.header & DMP_header_bitmap_Accel) > 0) // Check for Accel
				{
				acc->x = (float)dmpData.Raw_Accel.Data.X; // Extract the raw accelerometer data
				acc->y = (float)dmpData.Raw_Accel.Data.Y;
				acc->z = (float)dmpData.Raw_Accel.Data.Z;
				}

				if ( (dmpData.header & DMP_header_bitmap_Gyro) > 0 ) // Check for Gyro
				{
				gryo->x = (float)dmpData.Raw_Gyro.Data.X; // Extract the raw gyro data
				gryo->y = (float)dmpData.Raw_Gyro.Data.Y;
				gryo->z = (float)dmpData.Raw_Gyro.Data.Z;
				}

          return true;

        }

        if ((dmpData.header & DMP_header_bitmap_Quat9) > 0) {

        	double q0, q1, q2, q3;
	        q1 = ((double)dmpData.Quat9.Data.Q1) / 1073741824.0; // Convert to double. Divide by 2^30
	        q2 = ((double)dmpData.Quat9.Data.Q2) / 1073741824.0; // Convert to double. Divide by 2^30
	        q3 = ((double)dmpData.Quat9.Data.Q3) / 1073741824.0; // Convert to double. Divide by 2^30
	        q0 = 0;// sqrt(1.0 - ((q1 * q1) + (q2 * q2) + (q3 * q3)));


	        quaternion->w = q0;
	        quaternion->x = q1;
	        quaternion->y = q2;
	        quaternion->z = q3;


	        if ((dmpData.header & DMP_header_bitmap_Accel) > 0) // Check for Accel
			  {
				acc->x = (float)dmpData.Raw_Accel.Data.X; // Extract the raw accelerometer data
				acc->y = (float)dmpData.Raw_Accel.Data.Y;
				acc->z = (float)dmpData.Raw_Accel.Data.Z;
			  }

			  if ( (dmpData.header & DMP_header_bitmap_Gyro) > 0 ) // Check for Gyro
			  {
				gryo->x = (float)dmpData.Raw_Gyro.Data.X; // Extract the raw gyro data
				gryo->y = (float)dmpData.Raw_Gyro.Data.Y;
				gryo->z = (float)dmpData.Raw_Gyro.Data.Z;
			  }

			  if ( (dmpData.header & DMP_header_bitmap_Compass) > 0 ) // Check for Compass
			  {
				meg->x = (float)dmpData.Compass.Data.X; // Extract the compass data
				meg->y = (float)dmpData.Compass.Data.Y;
				meg->z = (float)dmpData.Compass.Data.Z;
			  }

            return true;
        }
    }
    return false;
}



void IMU_INIT(void)
{
    printf("Starting IMU initialization...\r\n");
    bool successUp = initializeIMU(IMU_UP_I2C, I2C_BUS_1, ICM_20948_I2C_ADDR_AD1, "IMU_UP");
    bool successDown = initializeIMU(IMU_DOWN_I2C, I2C_BUS_2, ICM_20948_I2C_ADDR_AD1, "IMU_DOWN");

    if (!successUp || !successDown ){
        printf("One or more IMUs failed to initialize.\r\n");
    } else {
        printf("All IMUs initialized successfully!\r\n");
    }

    osDelay(100); // �ȶ� IMU ��ʼ��

    int i = 100;

    while(i--) {

        bool new_data_up = readQuaternionFromDMP(&IMU_UP_I2C, &quat_up, &acc_up, &gryo_up, &meg_up);
        if (new_data_up) {
            printf("UP Quaternion: w=%.4f, x=%.4f, y=%.4f, z=%.4f\n",
                    quat_up.w, quat_up.x, quat_up.y, quat_up.z);
        }


        bool new_data_down = readQuaternionFromDMP(&IMU_DOWN_I2C, &quat_down, &acc_down, &gryo_down, &meg_down);
        if (new_data_down) {
            printf("DN Quaternion: w=%.4f, x=%.4f, y=%.4f, z=%.4f\n",
                    quat_down.w, quat_down.x, quat_down.y, quat_down.z);
        }

        osDelay(4);
    }


}



typedef struct {
    uint32_t sample_count;
    uint32_t last_sample_time;
    uint32_t last_calculation_time;
    float actual_frequency;
} IMU_Frequency_t;


IMU_Frequency_t imu_frequencies[IMU_COUNT] = {0};

#define FREQUENCY_CALC_INTERVAL 100


void IMU_Frequency_Init(void)
{
    for (int i = 0; i < IMU_COUNT; i++) {
        imu_frequencies[i].sample_count = 0;
        imu_frequencies[i].last_sample_time = HAL_GetTick();
        imu_frequencies[i].last_calculation_time = HAL_GetTick();
        imu_frequencies[i].actual_frequency = 0.0f;
    }
}


void UpdateIMUSamplingFrequency(uint8_t imu_index)
{
    imu_frequencies[imu_index].sample_count++;

    if (imu_frequencies[imu_index].sample_count >= FREQUENCY_CALC_INTERVAL) {
        uint32_t current_time = HAL_GetTick();
        uint32_t time_elapsed = current_time - imu_frequencies[imu_index].last_calculation_time;

        if (time_elapsed > 0) {
            imu_frequencies[imu_index].actual_frequency = (float)(FREQUENCY_CALC_INTERVAL * 1000.0f) / time_elapsed;

            printf("IMU %d Frequency: %.2f Hz\r\n", imu_index, imu_frequencies[imu_index].actual_frequency);
        }

        imu_frequencies[imu_index].sample_count = 0;
        imu_frequencies[imu_index].last_calculation_time = current_time;
    }
}



void IMU_LOOP(void)
{

    bool new_data_up = readQuaternionFromDMP(&IMU_UP_I2C, &quat_up, &acc_up, &gryo_up, &meg_up);
    if (new_data_up) {
        imu_data[IMU_UP].acc = acc_up;
        imu_data[IMU_UP].gyro = gryo_up;
        imu_data[IMU_UP].mag = meg_up;
        imu_data[IMU_UP].quat = quat_up;
//        printf("LEFT ACC: x=%.4f, y=%.4f, z=%.4f\n",
//        		imu_data[IMU_LEFT_UP].acc.x, imu_data[IMU_LEFT_UP].acc.y, imu_data[IMU_LEFT_UP].acc.z);
        set_imu_data(&imu_data[IMU_UP], IMU_UP);
		UpdateIMUSamplingFrequency(IMU_UP);

    }

    bool new_data_down = readQuaternionFromDMP(&IMU_DOWN_I2C, &quat_down, &acc_down, &gryo_down, &meg_down);
    if (new_data_down) {
        imu_data[IMU_DOWN].acc = acc_down;
        imu_data[IMU_DOWN].gyro = gryo_down;
        imu_data[IMU_DOWN].mag = meg_down;
        imu_data[IMU_DOWN].quat = quat_down;
        //printf("IMU_LOOP IMU_DOWN\r\n");
       // AddIMUDataToBuffer(IMU_LEFT_DOWN, imu_data[IMU_LEFT_DOWN].acc, imu_data[IMU_LEFT_DOWN].gyro, imu_data[IMU_LEFT_DOWN].mag, imu_data[IMU_LEFT_DOWN].quat);
        set_imu_data(&imu_data[IMU_DOWN], IMU_DOWN);
        UpdateIMUSamplingFrequency(IMU_DOWN);
    }
}


