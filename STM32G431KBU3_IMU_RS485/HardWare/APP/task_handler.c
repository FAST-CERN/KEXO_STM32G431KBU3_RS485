/*
 * Task_Handler.c
 *
 *  Created on: Aug 9, 2025
 *      Author: ruich
 */
#include "task_handler.h"


task_handler app_task_handler;


void task_handler_init(void)
{
	app_task_handler.task_10ms_flag = 0;
	app_task_handler.task_20ms_flag = 0;
	app_task_handler.task_50ms_flag = 0;
	app_task_handler.task_100ms_flag = 0;

	app_task_handler.task_10ms_cnt = 0;
	app_task_handler.task_20ms_cnt = 0;
	app_task_handler.task_50ms_cnt = 0;
	app_task_handler.task_100ms_cnt = 0;
}


// run per 1ms
void task_handler_callback(void){
	app_task_handler.task_10ms_cnt ++;

	if(app_task_handler.task_10ms_cnt >= 10){
		app_task_handler.task_10ms_flag = 1;
		app_task_handler.task_10ms_cnt = 0;

		app_task_handler.task_20ms_cnt ++;
		app_task_handler.task_50ms_cnt ++;
		app_task_handler.task_100ms_cnt ++;

		if(app_task_handler.task_20ms_cnt >= 2){
			app_task_handler.task_20ms_flag = 1;
			app_task_handler.task_20ms_cnt = 0;
		}

		if(app_task_handler.task_50ms_cnt >= 5){
			app_task_handler.task_50ms_flag = 1;
			app_task_handler.task_50ms_cnt = 0;
		}

		if(app_task_handler.task_100ms_cnt >= 10){
			app_task_handler.task_100ms_flag = 1;
			app_task_handler.task_100ms_cnt = 0;
		}
	}
}


