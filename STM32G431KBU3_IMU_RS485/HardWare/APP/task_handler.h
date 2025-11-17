/*
 * task_handler.h
 *
 *  Created on: Aug 9, 2025
 *      Author: ruich
 */

#ifndef APP_TASK_HANDLER_H_
#define APP_TASK_HANDLER_H_

#include "stdint.h"

typedef struct {
	volatile uint8_t task_10ms_flag;
	volatile uint8_t task_20ms_flag;
	volatile uint8_t task_50ms_flag;
	volatile uint8_t task_100ms_flag;

	volatile uint16_t task_10ms_cnt;
	volatile uint16_t task_20ms_cnt;
	volatile uint16_t task_50ms_cnt;
	volatile uint16_t task_100ms_cnt;
} task_handler;

extern task_handler app_task_handler;

void task_handler_init(void);
void task_handler_callback(void);


#endif /* APP_TASK_HANDLER_H_ */
