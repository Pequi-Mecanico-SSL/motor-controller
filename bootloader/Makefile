# SWD install goes through the top-level Makefile (handles write protection)
CORE ?= $(HOME)/.arduino15/packages/STMicroelectronics/hardware/stm32/2.12.0
CMSIS ?= $(HOME)/.arduino15/packages/STMicroelectronics/tools/CMSIS/6.2.0/CMSIS/Core/Include
CC = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
CFLAGS = -mcpu=cortex-m4 -mthumb -Os -g -Wall -Wextra -std=c11 -ffreestanding \
         -fno-tree-loop-distribute-patterns -ffunction-sections -fdata-sections \
         -DSTM32G431xx -I$(CORE)/system/Drivers/CMSIS/Device/ST/STM32G4xx/Include -I$(CMSIS)
LDFLAGS = -nostdlib -T canboot.ld -Wl,--gc-sections -Wl,-Map=build/canboot.map -lgcc

build/canboot.bin: build/canboot.elf
	$(OBJCOPY) -O binary $< $@
	arm-none-eabi-size $<

build/canboot.elf: canboot.c canboot.ld Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) canboot.c $(LDFLAGS) -o $@

clean:
	rm -rf build
.PHONY: clean
