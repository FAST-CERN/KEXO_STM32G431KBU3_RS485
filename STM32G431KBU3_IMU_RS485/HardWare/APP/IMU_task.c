#include "IMU_task.h"
//#include "cmsis_os.h"
#include <stdio.h>

#include "imu.h"
#include "global_param.h"
#include  "BMI088_APP.h"
#define IMU_TYPE BMI088

void app_imu_task_init()
{
#if IMU_TYPE == BMI088
	imu_bmi088_Init(1);
	imu_bmi088_Init(2);
//    while (!all_devices_initialized()) {
//    	osDelay(100);
//    }
//
//    printf("All devices initialized, entering IMU main loop.\r\n");
#elif IMU_TYPE == 20948
	IMU_INIT();
#else
    // 处理未知类型，可添加错误处理代码
    // printf("未知的 IMU 类型，请检查 IMU_TYPE 宏定义。\n");
#endif


}

void app_imu_task_loop()
{

#if IMU_TYPE == BMI088
    IMU_BMI088_LOOP();
#elif IMU_TYPE == 20948
    //IMU_LOOP();
#else
    // 处理未知类型，可添加错误处理代码
    // printf("未知的 IMU 类型，请检查 IMU_TYPE 宏定义。\n");
#endif

	osDelay(1);
}


