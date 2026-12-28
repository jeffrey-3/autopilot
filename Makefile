CC      = arm-none-eabi-gcc
CXX     = arm-none-eabi-g++
OBJCOPY = arm-none-eabi-objcopy
FLAGS   = -mcpu=cortex-m4 -mthumb -Os -ffunction-sections -fdata-sections

SRC_DIR   = firmware/src
BUILD_DIR = firmware/build
LDSCRIPT  = $(SRC_DIR)/stm32wle5cc.ld

OBJS = $(BUILD_DIR)/startup.o $(BUILD_DIR)/main.o
ELF  = $(BUILD_DIR)/blink.elf
BIN  = $(BUILD_DIR)/blink.bin

all: $(BIN)

$(BUILD_DIR):
	mkdir -p $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.S | $(BUILD_DIR)
	$(CC) $(FLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp | $(BUILD_DIR)
	$(CXX) $(FLAGS) -c $< -o $@

$(ELF): $(OBJS) $(LDSCRIPT)
	$(CC) $(FLAGS) -nostdlib -Wl,-T,$(LDSCRIPT) -Wl,--gc-sections $(OBJS) -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

flash: $(BIN)
	st-flash --reset write $(BIN) 0x08000000

flash-cube: $(ELF)
	STM32_Programmer_CLI -c port=SWD -w $(ELF) -rst

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all flash flash-cube clean
