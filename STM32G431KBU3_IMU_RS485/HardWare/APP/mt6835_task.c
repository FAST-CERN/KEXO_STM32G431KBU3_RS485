#include "mt6835_task.h"
//#include "cmsis_os.h"
#include <stdio.h>

#include "mt6835.h"
#include "spi.h"
#include "global_param.h"






void app_mt6835_task_init()
{

    printf("Initializing MT6835 task...\r\n");

    bool success1 = true;

    MT6835_Init(MT6835_CS1);

    g_device_status.mt6835_cs1_init = success1;

//    osSemaphoreRelease(initSemaphore);

    osDelay(200);

    if (success1)
    {
        printf("MT6835 task initialization complete.\r\n");
    }
    else
    {
        printf("MT6835 task initialization incomplete with errors.\r\n");
    }

//    while (!all_devices_initialized())
//    {
//        osDelay(100);
//    }
//    printf("All devices initialized, entering MT6835 main loop.\r\n");
}

EncoderData encoder_data1;

void app_mt6835_task_loop()
{

    encoder_data1.angle = ReadAngle_Burst_8bits(MT6835_CS1) * 360.0 / 0x1fffff;

    if (encoder_data1.angle <= 180)
    {
        encoder_data1.angle = -1 * encoder_data1.angle;
    }
    else
    {
        encoder_data1.angle = 360.0 - encoder_data1.angle;
    }

    set_encoder_data(&encoder_data1, 0);

//    printf("MT6835 ANGLE: %f\r\n", encoder_data1.angle);


    //osDelay(7);
}

