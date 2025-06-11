#ifndef __MT6835_TASK_H__
#define __MT6835_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"


void app_mt6835_task_init();

void app_mt6835_task_loop();

void start_encoder_monitoring();

void stop_encoder_monitoring();


#ifdef __cplusplus
}
#endif

#endif

