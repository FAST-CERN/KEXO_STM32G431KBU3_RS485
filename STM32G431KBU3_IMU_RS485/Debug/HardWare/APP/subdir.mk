################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../HardWare/APP/IMU_task_bk.c \
../HardWare/APP/global_param.c \
../HardWare/APP/mt6835_task.c \
../HardWare/APP/task_handler.c 

C_DEPS += \
./HardWare/APP/IMU_task_bk.d \
./HardWare/APP/global_param.d \
./HardWare/APP/mt6835_task.d \
./HardWare/APP/task_handler.d 

OBJS += \
./HardWare/APP/IMU_task_bk.o \
./HardWare/APP/global_param.o \
./HardWare/APP/mt6835_task.o \
./HardWare/APP/task_handler.o 


# Each subdirectory must supply rules for building sources it contributes
HardWare/APP/%.o HardWare/APP/%.su HardWare/APP/%.cyclo: ../HardWare/APP/%.c HardWare/APP/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx -DARM_MATH_CM4 -DARM_MATH_MATRIX_CHECK -DARM_MATH_ROUNDING -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/Drivers/CMSIS/DSP/Include" -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I"../HardWare/ICM20948/Src" -I"../HardWare/MT6835" -I"../HardWare/ICM20948/Inc" -I../HardWare/APP -I../HardWare/BMI088 -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/HardWare/APP/IMU" -O1 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-HardWare-2f-APP

clean-HardWare-2f-APP:
	-$(RM) ./HardWare/APP/IMU_task_bk.cyclo ./HardWare/APP/IMU_task_bk.d ./HardWare/APP/IMU_task_bk.o ./HardWare/APP/IMU_task_bk.su ./HardWare/APP/global_param.cyclo ./HardWare/APP/global_param.d ./HardWare/APP/global_param.o ./HardWare/APP/global_param.su ./HardWare/APP/mt6835_task.cyclo ./HardWare/APP/mt6835_task.d ./HardWare/APP/mt6835_task.o ./HardWare/APP/mt6835_task.su ./HardWare/APP/task_handler.cyclo ./HardWare/APP/task_handler.d ./HardWare/APP/task_handler.o ./HardWare/APP/task_handler.su

.PHONY: clean-HardWare-2f-APP

