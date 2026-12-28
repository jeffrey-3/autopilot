CC      = arm-none-eabi-gcc
CXX     = arm-none-eabi-g++
OBJCOPY = arm-none-eabi-objcopy
FLAGS   = -mcpu=cortex-m4 -mthumb -Os -ffunction-sections -fdata-sections

SRC_DIR   = firmware/src
BUILD_DIR = firmware/build
TARGET    ?= autopilot
LDSCRIPT  = $(SRC_DIR)/platform/stm32wle5cc.ld

INCLUDES  = -I$(SRC_DIR)

# Sources shared across targets plus the selected target's app/board code
SRC_DIRS  = $(wildcard $(SRC_DIR)/platform $(SRC_DIR)/common \
                       $(SRC_DIR)/app/$(TARGET) $(SRC_DIR)/board/$(TARGET))

ASRCS     = $(shell find $(SRC_DIRS) -name '*.S')
CSRCS     = $(shell find $(SRC_DIRS) -name '*.c')
CXXSRCS   = $(shell find $(SRC_DIRS) -name '*.cpp')

OBJS      = $(patsubst $(SRC_DIR)/%.S,$(BUILD_DIR)/%.o,$(ASRCS)) \
            $(patsubst $(SRC_DIR)/%.c,$(BUILD_DIR)/%.o,$(CSRCS)) \
            $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%.o,$(CXXSRCS))

ELF       = $(BUILD_DIR)/$(TARGET).elf
BIN       = $(BUILD_DIR)/$(TARGET).bin

all: $(BIN)

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.S
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) $(INCLUDES) -c $< -o $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(FLAGS) $(INCLUDES) -c $< -o $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(FLAGS) $(INCLUDES) -c $< -o $@

$(ELF): $(OBJS) $(LDSCRIPT)
	@mkdir -p $(dir $@)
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
