#ifndef IMU_H
#define IMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

#define IMU_COUNT 2

typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quaternion_t;

typedef struct {
    float x;
    float y;
    float z;
} Acc_t;

typedef struct {
    float x;
    float y;
    float z;
} Gryo_t;

typedef struct {
    float x;
    float y;
    float z;
} Meg_t;

typedef struct {
    Acc_t acc;
    Gryo_t gyro;
    Meg_t mag;
    Quaternion_t quat;
    bool dataReady;
} IMU_Data_t;

// ���� IMU �� ID
typedef enum {
    IMU_UP = 0,
    IMU_DOWN,
} IMU_ID;



void IMU_INIT(void);

void IMU_LOOP(void);

void create_imu_process_thread(void);

#ifdef __cplusplus
}
#endif


#endif /* IMU_H */
