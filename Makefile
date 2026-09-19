# GCC build for Hiwonder RosRobotController Lite / STM32F407VET6
# Generated from MDK-ARM/RosRobotControllerM4.uvprojx.

TARGET := RosRobotControllerM4
BUILD_DIR := build-gcc

PREFIX ?= arm-none-eabi-
CC      := $(PREFIX)gcc
AS      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

include gcc/sources.mk
include gcc/includes.mk

C_SOURCES += gcc/gcc_syscalls.c

DEFS := \
  -DUSE_HAL_DRIVER \
  -DSTM32F407xx \
  -DLV_CONF_INCLUDE_SIMPLE \
  -DLV_LVGL_H_INCLUDE_SIMPLE

CPU := -mcpu=cortex-m4 -mthumb
FPU := -mfpu=fpv4-sp-d16 -mfloat-abi=hard

COMMON_FLAGS := $(CPU) $(FPU) $(DEFS) $(INCLUDES) \
  -ffunction-sections -fdata-sections \
  -Wall -Wextra -Wno-unused-parameter

# Start with a conservative optimization level while validating the GCC port.
CFLAGS := $(COMMON_FLAGS) -std=gnu11 -Og -g3
ASFLAGS := $(CPU) $(FPU) -x assembler-with-cpp

LDSCRIPT := gcc/STM32F407VETX_FLASH.ld
LDFLAGS := $(CPU) $(FPU) \
  -T$(LDSCRIPT) \
  -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref \
  -Wl,--gc-sections \
  --specs=nano.specs \
  -Wl,--start-group -lc -lm -Wl,--end-group

C_OBJECTS := $(addprefix $(BUILD_DIR)/,$(C_SOURCES:.c=.o))
ASM_OBJECTS := $(addprefix $(BUILD_DIR)/,$(ASM_SOURCES:.s=.o))
OBJECTS := $(C_OBJECTS) $(ASM_OBJECTS)
DEPS := $(C_OBJECTS:.o=.d)

.PHONY: all clean size flash dump-check toolchain

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin size

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT)
	@mkdir -p $(dir $@)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(AS) $(ASFLAGS) -c $< -o $@

size: $(BUILD_DIR)/$(TARGET).elf
	$(SIZE) $<

toolchain:
	$(CC) --version

clean:
	rm -rf $(BUILD_DIR)

# Deliberately no automatic flash target yet. First prove that the GCC image
# links correctly and inspect it before programming hardware.

-include $(DEPS)
