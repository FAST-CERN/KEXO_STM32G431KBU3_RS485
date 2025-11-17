################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
CPP_SRCS += \
../HardWare/APP/IMU/ekf_ahrs.cpp \
../HardWare/APP/IMU/imu_icm20948_app.cpp \
../HardWare/APP/IMU/imu_task.cpp \
../HardWare/APP/IMU/sensor_data.cpp 

C_SRCS += \
../HardWare/APP/IMU/mahony_ahrs.c 

C_DEPS += \
./HardWare/APP/IMU/mahony_ahrs.d 

OBJS += \
./HardWare/APP/IMU/ekf_ahrs.o \
./HardWare/APP/IMU/imu_icm20948_app.o \
./HardWare/APP/IMU/imu_task.o \
./HardWare/APP/IMU/mahony_ahrs.o \
./HardWare/APP/IMU/sensor_data.o 

CPP_DEPS += \
./HardWare/APP/IMU/ekf_ahrs.d \
./HardWare/APP/IMU/imu_icm20948_app.d \
./HardWare/APP/IMU/imu_task.d \
./HardWare/APP/IMU/sensor_data.d 


# Each subdirectory must supply rules for building sources it contributes
HardWare/APP/IMU/%.o HardWare/APP/IMU/%.su HardWare/APP/IMU/%.cyclo: ../HardWare/APP/IMU/%.cpp HardWare/APP/IMU/subdir.mk
	arm-none-eabi-g++ "$<" -mcpu=cortex-m4 -std=gnu++14 -DUSE_HAL_DRIVER -DSTM32G431xx -DARM_MATH_CM4 -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I"../HardWare/ICM20948/Src" -I"../HardWare/MT6835" -I"../HardWare/ICM20948/Inc" -I../HardWare/APP -I../HardWare/BMI088 -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/HardWare/APP/IMU" -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/Drivers/CMSIS/DSP/Include" -O1 -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -fno-use-cxa-atexit -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
HardWare/APP/IMU/%.o HardWare/APP/IMU/%.su HardWare/APP/IMU/%.cyclo: ../HardWare/APP/IMU/%.c HardWare/APP/IMU/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -DUSE_HAL_DRIVER -DSTM32G431xx -DARM_MATH_CM4 -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I"../HardWare/ICM20948/Src" -I"../HardWare/MT6835" -I"../HardWare/ICM20948/Inc" -I../HardWare/APP -I../HardWare/BMI088 -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/HardWare/APP/IMU" -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/Drivers/CMSIS/DSP/Include" -O1 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-HardWare-2f-APP-2f-IMU

clean-HardWare-2f-APP-2f-IMU:
	-$(RM) ./HardWare/APP/IMU/ekf_ahrs.cyclo ./HardWare/APP/IMU/ekf_ahrs.d ./HardWare/APP/IMU/ekf_ahrs.o ./HardWare/APP/IMU/ekf_ahrs.su ./HardWare/APP/IMU/imu_icm20948_app.cyclo ./HardWare/APP/IMU/imu_icm20948_app.d ./HardWare/APP/IMU/imu_icm20948_app.o ./HardWare/APP/IMU/imu_icm20948_app.su ./HardWare/APP/IMU/imu_task.cyclo ./HardWare/APP/IMU/imu_task.d ./HardWare/APP/IMU/imu_task.o ./HardWare/APP/IMU/imu_task.su ./HardWare/APP/IMU/mahony_ahrs.cyclo ./HardWare/APP/IMU/mahony_ahrs.d ./HardWare/APP/IMU/mahony_ahrs.o ./HardWare/APP/IMU/mahony_ahrs.su ./HardWare/APP/IMU/sensor_data.cyclo ./HardWare/APP/IMU/sensor_data.d ./HardWare/APP/IMU/sensor_data.o ./HardWare/APP/IMU/sensor_data.su

.PHONY: clean-HardWare-2f-APP-2f-IMU

