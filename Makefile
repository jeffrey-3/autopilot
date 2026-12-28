CC      = arm-none-eabi-gcc
CXX     = arm-none-eabi-g++
OBJCOPY = arm-none-eabi-objcopy
FLAGS   = -mcpu=cortex-m4 -mthumb -Os -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti

SRC_DIR   = firmware/src
BUILD_DIR = firmware/build
TARGET    ?= autopilot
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

OBJS      = $(addprefix $(BUILD_DIR)/,$(notdir $(ASRCS:.S=.o) $(CSRCS:.c=.o) $(CXXSRCS:.cpp=.o)))

ELF       = $(BUILD_DIR)/blink.elf
BIN       = $(BUILD_DIR)/blink.bin

COMPILE_DB = firmware/compile_commands.json

all: $(COMPILE_DB) $(BIN)

# Compilation database for clangd (Helix), regenerated on every build
.PHONY: FORCE
FORCE:

$(COMPILE_DB): FORCE
	@printf '[' > $@
	@sep=''; \
	for src in $(CSRCS); do \
		obj="$(BUILD_DIR)/$$(basename $${src%.c}.o)"; \
		printf "%s\n  {\"directory\": \"$(CURDIR)\", \"file\": \"%s\", \"command\": \"$(CC) $(FLAGS) $(INCLUDES) -c %s -o %s\"}" "$$sep" "$$src" "$$src" "$$obj" >> $@; \
		sep=","; \
	done; \
	for src in $(CXXSRCS); do \
		obj="$(BUILD_DIR)/$$(basename $${src%.cpp}.o)"; \
		printf "%s\n  {\"directory\": \"$(CURDIR)\", \"file\": \"%s\", \"command\": \"$(CXX) $(FLAGS) $(INCLUDES) -c %s -o %s\"}" "$$sep" "$$src" "$$src" "$$obj" >> $@; \
		sep=","; \
	done; \
	printf '\n]\n' >> $@

$(BUILD_DIR):
	mkdir -p $@

$(BUILD_DIR)/%.o: %.S | $(BUILD_DIR)
	$(CC) $(FLAGS) $(INCLUDES) -c $< -o $@

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) $(FLAGS) $(INCLUDES) -c $< -o $@

$(BUILD_DIR)/%.o: %.cpp | $(BUILD_DIR)
	$(CXX) $(FLAGS) $(INCLUDES) -c $< -o $@

$(ELF): $(OBJS) $(LDSCRIPT) | $(BUILD_DIR)
	$(CC) $(FLAGS) -nostdlib -Wl,-T,$(LDSCRIPT) -Wl,--gc-sections $(OBJS) -lgcc -o $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

flash: $(BIN)
	st-flash --reset write $(BIN) 0x08000000

flash-cube: $(ELF)
	STM32_Programmer_CLI -c port=SWD -w $(ELF) -rst

clean:
	rm -rf $(BUILD_DIR)

.PHONY: all flash flash-cube clean
