#ifndef __GLOBAL_PARAM_H__
#define __GLOBAL_PARAM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
//#include "cmsis_os.h"
#include <stdbool.h>
#include <string.h>
#include "imu.h"

typedef struct {
    bool imu_up_init;
    bool imu_down_init;
    bool mt6835_cs1_init;
    char error_message[256];
} DeviceInitStatus;


extern DeviceInitStatus g_device_status;
extern bool success;
//extern osSemaphoreId_t initSemaphore;


bool all_devices_initialized();

void update_device_status(void);               // Update device initialization status
void update_init_progress(void);               // Update initialization progress


// USB data transmission settings
typedef struct {
    bool imu_data_enabled;       // Transmit IMU data over USB
    bool encoder_data_enabled;   // Transmit encoder data over USB
} UsbTransmitSettings;

// Encoder data structure
typedef struct {
    float angle;            // Current position in counts
} EncoderData;


// UI and application state
typedef struct {

    // IMU data (multiple sensors)
    IMU_Data_t imu_up;                       // Left upper IMU data
    IMU_Data_t imu_down;                     // Left lower IMU data

    // Encoder data
    EncoderData encoder1;                      // Encoder 1 data

    // System mutex for accessing shared data
    //osMutexId_t system_mutex;                  // Mutex for accessing system data

} SystemState;


extern SystemState g_system_state;             // System state

void init_system_mutex(void);

// Signal that a device is initialized
void signal_device_initialized(const char* device_name, bool status);

// Mutex management
void lock_system_state(void);
void unlock_system_state(void);

// Data access functions with mutex protection
void get_imu_data(IMU_Data_t* data, uint8_t imu_index);
void set_imu_data(const IMU_Data_t* data, uint8_t imu_index);

void get_encoder_data(EncoderData* data, uint8_t encoder_index);
void set_encoder_data(const EncoderData* data, uint8_t encoder_index);


//// USB transmission control
//void set_usb_transmission(bool imu_enabled, bool encoder_enabled);
//void transmit_data_over_usb(void);
//

#ifdef __cplusplus
}
#endif

#endif
