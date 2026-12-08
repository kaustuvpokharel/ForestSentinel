################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../source/ForestSentinel.c \
../source/semihost_hardfault.c 

S_SRCS += \
../source/sentinel.s 

C_DEPS += \
./source/ForestSentinel.d \
./source/semihost_hardfault.d 

OBJS += \
./source/ForestSentinel.o \
./source/semihost_hardfault.o \
./source/sentinel.o 


# Each subdirectory must supply rules for building sources it contributes
source/%.o: ../source/%.c source/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: MCU C Compiler'
	arm-none-eabi-gcc -D__REDLIB__ -DCPU_MK64FN1M0VLL12 -DCPU_MK64FN1M0VLL12_cm4 -DSDK_OS_BAREMETAL -DSDK_DEBUGCONSOLE=1 -DCR_INTEGER_PRINTF -DPRINTF_FLOAT_ENABLE=0 -DSERIAL_PORT_TYPE_UART=1 -D__MCUXPRESSO -D__USE_CMSIS -DDEBUG -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/board" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/source" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/utilities" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/drivers" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/device" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/component/serial_manager" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/component/lists" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/CMSIS" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/component/uart" -O0 -fno-common -g3 -gdwarf-4 -Wall -c -ffunction-sections -fdata-sections -fno-builtin -fmerge-constants -fmacro-prefix-map="$(<D)/"= -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -D__REDLIB__ -fstack-usage -specs=redlib.specs -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@:%.o=%.o)" -MT"$(@:%.o=%.d)" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '

source/%.o: ../source/%.s source/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: MCU Assembler'
	arm-none-eabi-gcc -c -x assembler-with-cpp -D__REDLIB__ -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/board" -I"/Users/kaustuvpokharel/Documents/MCUXpressoIDE_25.6.136/MicroProcessor/ForestSentinel/source" -g3 -gdwarf-4 -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -D__REDLIB__ -specs=redlib.specs -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


clean: clean-source

clean-source:
	-$(RM) ./source/ForestSentinel.d ./source/ForestSentinel.o ./source/semihost_hardfault.d ./source/semihost_hardfault.o ./source/sentinel.o

.PHONY: clean-source

