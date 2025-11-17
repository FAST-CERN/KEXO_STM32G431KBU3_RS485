################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
CPP_SRCS += \
../HardWare/ICM20948/Src/ICM_20948.cpp \
../HardWare/ICM20948/Src/imu.cpp 

C_SRCS += \
../HardWare/ICM20948/Src/ICM_20948_C.c 

C_DEPS += \
./HardWare/ICM20948/Src/ICM_20948_C.d 

OBJS += \
./HardWare/ICM20948/Src/ICM_20948.o \
./HardWare/ICM20948/Src/ICM_20948_C.o \
./HardWare/ICM20948/Src/imu.o 

CPP_DEPS += \
./HardWare/ICM20948/Src/ICM_20948.d \
./HardWare/ICM20948/Src/imu.d 


# Each subdirectory must supply rules for building sources it contributes
HardWare/ICM20948/Src/%.o HardWare/ICM20948/Src/%.su HardWare/ICM20948/Src/%.cyclo: ../HardWare/ICM20948/Src/%.cpp HardWare/ICM20948/Src/subdir.mk
	arm-none-eabi-g++ "$<" -mcpu=cortex-m4 -std=gnu++14 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx -DARM_MATH_CM4 -DARM_MATH_MATRIX_CHECK -DARM_MATH_ROUNDING -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I"../HardWare/ICM20948/Src" -I"../HardWare/MT6835" -I"../HardWare/ICM20948/Inc" -I../HardWare/APP -I../HardWare/BMI088 -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/HardWare/APP/IMU" -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/Drivers/CMSIS/DSP/Include" -O1 -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -fno-use-cxa-atexit -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
HardWare/ICM20948/Src/%.o HardWare/ICM20948/Src/%.su HardWare/ICM20948/Src/%.cyclo: ../HardWare/ICM20948/Src/%.c HardWare/ICM20948/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx -DARM_MATH_CM4 -DARM_MATH_MATRIX_CHECK -DARM_MATH_ROUNDING -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/Drivers/CMSIS/DSP/Include" -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I"../HardWare/ICM20948/Src" -I"../HardWare/MT6835" -I"../HardWare/ICM20948/Inc" -I../HardWare/APP -I../HardWare/BMI088 -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/HardWare/APP/IMU" -O1 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-HardWare-2f-ICM20948-2f-Src

clean-HardWare-2f-ICM20948-2f-Src:
	-$(RM) ./HardWare/ICM20948/Src/ICM_20948.cyclo ./HardWare/ICM20948/Src/ICM_20948.d ./HardWare/ICM20948/Src/ICM_20948.o ./HardWare/ICM20948/Src/ICM_20948.su ./HardWare/ICM20948/Src/ICM_20948_C.cyclo ./HardWare/ICM20948/Src/ICM_20948_C.d ./HardWare/ICM20948/Src/ICM_20948_C.o ./HardWare/ICM20948/Src/ICM_20948_C.su ./HardWare/ICM20948/Src/imu.cyclo ./HardWare/ICM20948/Src/imu.d ./HardWare/ICM20948/Src/imu.o ./HardWare/ICM20948/Src/imu.su

.PHONY: clean-HardWare-2f-ICM20948-2f-Src

