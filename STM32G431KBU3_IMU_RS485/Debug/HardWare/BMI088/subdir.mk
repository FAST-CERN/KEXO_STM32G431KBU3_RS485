################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../HardWare/BMI088/BMI088_APP.c 

C_DEPS += \
./HardWare/BMI088/BMI088_APP.d 

OBJS += \
./HardWare/BMI088/BMI088_APP.o 


# Each subdirectory must supply rules for building sources it contributes
HardWare/BMI088/%.o HardWare/BMI088/%.su HardWare/BMI088/%.cyclo: ../HardWare/BMI088/%.c HardWare/BMI088/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx -DARM_MATH_CM4 -DARM_MATH_MATRIX_CHECK -DARM_MATH_ROUNDING -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/Drivers/CMSIS/DSP/Include" -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I"../HardWare/ICM20948/Src" -I"../HardWare/MT6835" -I"../HardWare/ICM20948/Inc" -I../HardWare/APP -I../HardWare/BMI088 -I"D:/WORK/2025-07-REW/Code/KEXO_STM32G431KBU3_RS485/STM32G431KBU3_IMU_RS485/HardWare/APP/IMU" -O1 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-HardWare-2f-BMI088

clean-HardWare-2f-BMI088:
	-$(RM) ./HardWare/BMI088/BMI088_APP.cyclo ./HardWare/BMI088/BMI088_APP.d ./HardWare/BMI088/BMI088_APP.o ./HardWare/BMI088/BMI088_APP.su

.PHONY: clean-HardWare-2f-BMI088

