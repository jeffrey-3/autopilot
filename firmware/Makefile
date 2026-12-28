CC      = arm-none-eabi-gcc
CXX     = arm-none-eabi-g++
OBJCOPY = arm-none-eabi-objcopy
FLAGS   = -mcpu=cortex-m4 -mthumb -Os -ffunction-sections -fdata-sections

all: blink.bin

startup.o: startup.S
	$(CC) $(FLAGS) -c $< -o $@

main.o: main.cpp
	$(CXX) $(FLAGS) -c $< -o $@

blink.elf: startup.o main.o stm32wle5cc.ld
	$(CC) $(FLAGS) -nostdlib -Wl,-T,stm32wle5cc.ld -Wl,--gc-sections startup.o main.o -o $@

blink.bin: blink.elf
	$(OBJCOPY) -O binary $< $@

flash: blink.bin
	st-flash --reset write blink.bin 0x08000000

flash-cube: blink.elf
	STM32_Programmer_CLI -c port=SWD -w blink.elf -rst

clean:
	rm -f *.o blink.elf blink.bin

.PHONY: all flash flash-cube clean
