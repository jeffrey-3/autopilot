CC      = arm-none-eabi-gcc
CXX     = arm-none-eabi-g++
OBJCOPY = arm-none-eabi-objcopy
FLAGS   = -mcpu=cortex-m4 -mthumb -Os -ffunction-sections -fdata-sections

SRC_DIR   = firmware/src
BUILD_DIR = firmware/build
TARGET    ?= autopilot
OBJ_DIR   = $(BUILD_DIR)/$(TARGET)
LDSCRIPT  = $(SRC_DIR)/platform/stm32wle5cc.ld

INCLUDES  = -I$(SRC_DIR)

# Sources shared across targets plus the selected target's app/board code
SRC_DIRS  = $(wildcard $(SRC_DIR)/platform $(SRC_DIR)/common \
                       $(SRC_DIR)/app/$(TARGET) $(SRC_DIR)/board/$(TARGET))

# Search source directories when resolving object prerequisites
VPATH     = $(shell find $(SRC_DIRS) -type d)

ASRCS     = $(shell find $(SRC_DIRS) -name '*.S')
CSRCS     = $(shell find $(SRC_DIRS) -name '*.c')
CXXSRCS   = $(shell find $(SRC_DIRS) -name '*.cpp')

OBJS      = $(addprefix $(OBJ_DIR)/,$(notdir $(ASRCS:.S=.o) $(CSRCS:.c=.o) $(CXXSRCS:.cpp=.o)))

ELF       = $(OBJ_DIR)/$(TARGET).elf
BIN       = $(OBJ_DIR)/$(TARGET).bin

all: $(BIN)

$(OBJ_DIR):
	mkdir -p $@

$(OBJ_DIR)/%.o: %.S | $(OBJ_DIR)
	$(CC) $(FLAGS) $(INCLUDES) -c $< -o $@

$(OBJ_DIR)/%.o: %.c | $(OBJ_DIR)
	$(CC) $(FLAGS) $(INCLUDES) -c $< -o $@

$(OBJ_DIR)/%.o: %.cpp | $(OBJ_DIR)
	$(CXX) $(FLAGS) $(INCLUDES) -c $< -o $@

$(ELF): $(OBJS) $(LDSCRIPT) | $(OBJ_DIR)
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
