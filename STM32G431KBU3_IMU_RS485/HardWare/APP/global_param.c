#include "main.h"
#include "global_param.h"
//#include "cmsis_os.h"
#include <stdio.h>
#include <stdbool.h>

bool success = 1;

//osSemaphoreId_t initSemaphore;

DeviceInitStatus g_device_status = {
    .imu_up_init = false,
    .imu_down_init = false,
    .mt6835_cs1_init = false,
    .error_message = ""
};

bool all_devices_initialized() {
    return (g_device_status.imu_up_init &&
            g_device_status.imu_down_init &&
            g_device_status.mt6835_cs1_init);
}


// Initialize system state
SystemState g_system_state = {
};

// Mutex definition for system state access
//osMutexId_t system_state_mutex_id = NULL;
//const osMutexAttr_t system_state_mutex_attributes = {
//  .name = "system_state_mutex"
//};


// Signal that a device has been initialized
void signal_device_initialized(const char* device_name, bool status) {
    // Lock for thread safety when updating status
    lock_system_state();

    if (strcmp(device_name, "imu_up") == 0) {
        g_device_status.imu_up_init = status;
    } else if (strcmp(device_name, "imu_down") == 0) {
        g_device_status.imu_down_init = status;
    }  else if (strcmp(device_name, "mt6835_cs1") == 0) {
        g_device_status.mt6835_cs1_init = status;
    }

    // If initialization failed, set error message
    if (!status) {
        snprintf(g_device_status.error_message, sizeof(g_device_status.error_message),
                 "Failed to initialize %s", device_name);
    }

    unlock_system_state();

    // Release the init semaphore to update UI or other waiting threads
    //osSemaphoreRelease(initSemaphore);
}

// Initialize the system mutex
void init_system_mutex(void) {
//    if (system_state_mutex_id == NULL) {
//        system_state_mutex_id = osMutexNew(&system_state_mutex_attributes);
//    }
}

// Lock the system state mutex
void lock_system_state(void) {
//   if (system_state_mutex_id != NULL) {
//   	osMutexAcquire(system_state_mutex_id, osWaitForever);
//   }
}

// Unlock the system state mutex
void unlock_system_state(void) {
//   if (system_state_mutex_id != NULL) {
//       osMutexRelease(system_state_mutex_id);
//   }
}

// Get IMU data with mutex protection
void get_imu_data(IMU_Data_t* data, uint8_t imu_index) {
    if (data == NULL) return;

    lock_system_state();

    switch (imu_index) {
        case 0:
            memcpy(data, &g_system_state.imu_up, sizeof(IMU_Data_t));
            break;
        case 1:
            memcpy(data, &g_system_state.imu_down, sizeof(IMU_Data_t));
            break;
        default:
            // Invalid index
            break;
    }

    unlock_system_state();
}

// Set IMU data with mutex protection
void set_imu_data(const IMU_Data_t* data, uint8_t imu_index) {
    if (data == NULL) return;

    lock_system_state();

    switch (imu_index) {
        case 0:
            memcpy(&g_system_state.imu_up, data, sizeof(IMU_Data_t));
            break;
        case 1:
            memcpy(&g_system_state.imu_down, data, sizeof(IMU_Data_t));
            break;
        default:
            // Invalid index
            break;
    }
    unlock_system_state();
}

// Get encoder data with mutex protection
void get_encoder_data(EncoderData* data, uint8_t encoder_index) {
    if (data == NULL) return;

    lock_system_state();

    switch (encoder_index) {
        case 0:
            memcpy(data, &g_system_state.encoder1, sizeof(EncoderData));
            break;
        default:
            // Invalid index
            break;
    }

    unlock_system_state();
}

// Set encoder data with mutex protection
void set_encoder_data(const EncoderData* data, uint8_t encoder_index) {
    if (data == NULL) return;

    lock_system_state();

    switch (encoder_index) {
        case 0:
            memcpy(&g_system_state.encoder1, data, sizeof(EncoderData));
            break;
        default:
            // Invalid index
            break;
    }

    unlock_system_state();
}


