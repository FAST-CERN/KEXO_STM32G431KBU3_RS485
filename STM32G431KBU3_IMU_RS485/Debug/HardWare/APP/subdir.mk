################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../HardWare/APP/IMU_task.c \
../HardWare/APP/global_param.c \
../HardWare/APP/mt6835_task.c 

C_DEPS += \
./HardWare/APP/IMU_task.d \
./HardWare/APP/global_param.d \
./HardWare/APP/mt6835_task.d 

OBJS += \
./HardWare/APP/IMU_task.o \
./HardWare/APP/global_param.o \
./HardWare/APP/mt6835_task.o 


# Each subdirectory must supply rules for building sources it contributes
HardWare/APP/%.o HardWare/APP/%.su HardWare/APP/%.cyclo: ../HardWare/APP/%.c HardWare/APP/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I"../HardWare/ICM20948/Src" -I"../HardWare/MT6835" -I"../HardWare/ICM20948/Inc" -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../HardWare/APP -I../HardWare/BMI088 -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-HardWare-2f-APP

clean-HardWare-2f-APP:
	-$(RM) ./HardWare/APP/IMU_task.cyclo ./HardWare/APP/IMU_task.d ./HardWare/APP/IMU_task.o ./HardWare/APP/IMU_task.su ./HardWare/APP/global_param.cyclo ./HardWare/APP/global_param.d ./HardWare/APP/global_param.o ./HardWare/APP/global_param.su ./HardWare/APP/mt6835_task.cyclo ./HardWare/APP/mt6835_task.d ./HardWare/APP/mt6835_task.o ./HardWare/APP/mt6835_task.su

.PHONY: clean-HardWare-2f-APP

