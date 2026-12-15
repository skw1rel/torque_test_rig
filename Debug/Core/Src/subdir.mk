################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/StepDir_commands.c \
../Core/Src/adc.c \
../Core/Src/bldc_commands.c \
../Core/Src/current_sense.c \
../Core/Src/dma.c \
../Core/Src/encoder_abz.c \
../Core/Src/filters.c \
../Core/Src/foc_control.c \
../Core/Src/gpio.c \
../Core/Src/magtrol.c \
../Core/Src/main.c \
../Core/Src/park_clarke.c \
../Core/Src/pid_control.c \
../Core/Src/stm32g4xx_hal_msp.c \
../Core/Src/stm32g4xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c \
../Core/Src/system_stm32g4xx.c \
../Core/Src/tim.c \
../Core/Src/uart.c \
../Core/Src/usart.c 

OBJS += \
./Core/Src/StepDir_commands.o \
./Core/Src/adc.o \
./Core/Src/bldc_commands.o \
./Core/Src/current_sense.o \
./Core/Src/dma.o \
./Core/Src/encoder_abz.o \
./Core/Src/filters.o \
./Core/Src/foc_control.o \
./Core/Src/gpio.o \
./Core/Src/magtrol.o \
./Core/Src/main.o \
./Core/Src/park_clarke.o \
./Core/Src/pid_control.o \
./Core/Src/stm32g4xx_hal_msp.o \
./Core/Src/stm32g4xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o \
./Core/Src/system_stm32g4xx.o \
./Core/Src/tim.o \
./Core/Src/uart.o \
./Core/Src/usart.o 

C_DEPS += \
./Core/Src/StepDir_commands.d \
./Core/Src/adc.d \
./Core/Src/bldc_commands.d \
./Core/Src/current_sense.d \
./Core/Src/dma.d \
./Core/Src/encoder_abz.d \
./Core/Src/filters.d \
./Core/Src/foc_control.d \
./Core/Src/gpio.d \
./Core/Src/magtrol.d \
./Core/Src/main.d \
./Core/Src/park_clarke.d \
./Core/Src/pid_control.d \
./Core/Src/stm32g4xx_hal_msp.d \
./Core/Src/stm32g4xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d \
./Core/Src/system_stm32g4xx.d \
./Core/Src/tim.d \
./Core/Src/uart.d \
./Core/Src/usart.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/StepDir_commands.cyclo ./Core/Src/StepDir_commands.d ./Core/Src/StepDir_commands.o ./Core/Src/StepDir_commands.su ./Core/Src/adc.cyclo ./Core/Src/adc.d ./Core/Src/adc.o ./Core/Src/adc.su ./Core/Src/bldc_commands.cyclo ./Core/Src/bldc_commands.d ./Core/Src/bldc_commands.o ./Core/Src/bldc_commands.su ./Core/Src/current_sense.cyclo ./Core/Src/current_sense.d ./Core/Src/current_sense.o ./Core/Src/current_sense.su ./Core/Src/dma.cyclo ./Core/Src/dma.d ./Core/Src/dma.o ./Core/Src/dma.su ./Core/Src/encoder_abz.cyclo ./Core/Src/encoder_abz.d ./Core/Src/encoder_abz.o ./Core/Src/encoder_abz.su ./Core/Src/filters.cyclo ./Core/Src/filters.d ./Core/Src/filters.o ./Core/Src/filters.su ./Core/Src/foc_control.cyclo ./Core/Src/foc_control.d ./Core/Src/foc_control.o ./Core/Src/foc_control.su ./Core/Src/gpio.cyclo ./Core/Src/gpio.d ./Core/Src/gpio.o ./Core/Src/gpio.su ./Core/Src/magtrol.cyclo ./Core/Src/magtrol.d ./Core/Src/magtrol.o ./Core/Src/magtrol.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/park_clarke.cyclo ./Core/Src/park_clarke.d ./Core/Src/park_clarke.o ./Core/Src/park_clarke.su ./Core/Src/pid_control.cyclo ./Core/Src/pid_control.d ./Core/Src/pid_control.o ./Core/Src/pid_control.su ./Core/Src/stm32g4xx_hal_msp.cyclo ./Core/Src/stm32g4xx_hal_msp.d ./Core/Src/stm32g4xx_hal_msp.o ./Core/Src/stm32g4xx_hal_msp.su ./Core/Src/stm32g4xx_it.cyclo ./Core/Src/stm32g4xx_it.d ./Core/Src/stm32g4xx_it.o ./Core/Src/stm32g4xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su ./Core/Src/system_stm32g4xx.cyclo ./Core/Src/system_stm32g4xx.d ./Core/Src/system_stm32g4xx.o ./Core/Src/system_stm32g4xx.su ./Core/Src/tim.cyclo ./Core/Src/tim.d ./Core/Src/tim.o ./Core/Src/tim.su ./Core/Src/uart.cyclo ./Core/Src/uart.d ./Core/Src/uart.o ./Core/Src/uart.su ./Core/Src/usart.cyclo ./Core/Src/usart.d ./Core/Src/usart.o ./Core/Src/usart.su

.PHONY: clean-Core-2f-Src

