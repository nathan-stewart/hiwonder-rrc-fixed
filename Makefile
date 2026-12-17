# GCC build for Hiwonder RosRobotController Lite / STM32F407VET6
# Generated from MDK-ARM/RosRobotControllerM4.uvprojx.

TARGET := RosRobotControllerM4
BUILD_DIR := build-gcc

PREFIX ?= arm-none-eabi-
HOST_CC ?= cc
CC      := $(PREFIX)gcc
AS      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

include gcc/sources.mk
include gcc/includes.mk

C_SOURCES += gcc/gcc_syscalls.c

# Isolated startup-failure diagnostic build. Keep this opt-in so production
# firmware retains the normal scheduler, fault, and allocation behavior.
ifeq ($(STARTUP_DIAGNOSTICS),1)
C_SOURCES += Hiwonder/System/startup_diagnostics.c
endif

DEFS := \
  -DUSE_HAL_DRIVER \
  -DSTM32F407xx \
  -DLV_CONF_INCLUDE_SIMPLE \
  -DLV_LVGL_H_INCLUDE_SIMPLE

# Temporary host-serial GPIO diagnostic. Never enabled in production.
ifeq ($(PD10_PD11_HOST_DIAGNOSTIC),1)
DEFS += -DPD10_PD11_HOST_DIAGNOSTIC
endif

# The servo transaction snapshot endpoint is diagnostic-build only.
ifeq ($(SERIAL_SERVO_DIAGNOSTICS),1)
DEFS += -DSERIAL_SERVO_DIAGNOSTICS
endif

# A short printable build identity is returned to the host on request.
RRC_BUILD_ID ?= unknown;mode=unspecified
DEFS += -DRRC_BUILD_ID='"$(RRC_BUILD_ID)"'

ifeq ($(STARTUP_DIAGNOSTICS),1)
DEFS += -DSTARTUP_DIAGNOSTICS
endif

# Diagnostic-only synthetic pack voltage input for physical acceptance tests.
ifeq ($(BATTERY_SHUTDOWN_DIAGNOSTIC),1)
DEFS += -DBATTERY_SHUTDOWN_DIAGNOSTIC
endif

# Autonomous RGB2 status indication is on in normal builds. The one-shot
# hardware test takes precedence when explicitly requested.
RGB_STATUS_LED ?= 1
RGB_HOST_PRESENCE_TIMEOUT_MS ?= 2000
RGB_DIAGNOSTIC_OVERRIDE_MS ?= 5000
RGB_FINAL_SHUTDOWN_GRACE_MS ?= 2000
ifeq ($(RGB_HARDWARE_TEST),1)
DEFS += -DRGB_LED_ENABLED -DRGB_HARDWARE_TEST
C_SOURCES += Hiwonder/Peripherals/rgb_led.c \
  Hiwonder/Peripherals/rgb_status_logic.c
else ifeq ($(RGB_STATUS_LED),1)
DEFS += -DRGB_LED_ENABLED -DRGB_STATUS_LED \
  -DRGB_HOST_PRESENCE_TIMEOUT_MS=$(RGB_HOST_PRESENCE_TIMEOUT_MS) \
  -DRGB_DIAGNOSTIC_OVERRIDE_MS=$(RGB_DIAGNOSTIC_OVERRIDE_MS) \
  -DRGB_FINAL_SHUTDOWN_GRACE_MS=$(RGB_FINAL_SHUTDOWN_GRACE_MS)
C_SOURCES += Hiwonder/Peripherals/rgb_led.c \
  Hiwonder/Peripherals/rgb_status_logic.c
endif

# Diagnostic build: blink the system LED from a dedicated RTOS task.
ifeq ($(SCHEDULER_BLINK_PROBE),1)
DEFS += -DSCHEDULER_BLINK_PROBE
endif

# Diagnostic build: send a known packet directly through USART1, bypassing the packet queue/DMA.
ifeq ($(UART1_TX_POLL_PROBE),1)
DEFS += -DUART1_TX_POLL_PROBE
endif

# Diagnostic build: drive PA6 directly at an audible frequency during app initialization.
ifeq ($(BUZZER_GPIO_SQUARE_PROBE),1)
DEFS += -DBUZZER_GPIO_SQUARE_PROBE
endif

# Diagnostic build: isolate USART3 pin/peripheral setup during boot.
ifeq ($(UART3_BOOT_ISOLATION),1)
DEFS += -DUART3_BOOT_ISOLATION
endif

# Diagnostic build: pulse the buzzer GPIO directly, without TIM12.
ifeq ($(BUZZER_GPIO_PROBE),1)
DEFS += -DBUZZER_GPIO_PROBE
endif

# Diagnostic build: drive PA6 as a TIM12 square wave before RTOS startup.
ifeq ($(BUZZER_TIM12_PROBE),1)
DEFS += -DBUZZER_TIM12_PROBE
endif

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

.PHONY: all clean size toolchain test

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

test:
	@mkdir -p /tmp/rrc_fixed_tests
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Portings \
	  tests/test_imu_lifecycle.c -o /tmp/rrc_fixed_tests/test_imu_lifecycle
	/tmp/rrc_fixed_tests/test_imu_lifecycle
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Portings -I Hiwonder/Peripherals \
	  tests/test_imu_runtime.c -o /tmp/rrc_fixed_tests/test_imu_runtime
	/tmp/rrc_fixed_tests/test_imu_runtime
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Portings \
	  tests/test_i2c2_bus_recovery.c Hiwonder/Portings/i2c2_bus_recovery.c \
	  -o /tmp/rrc_fixed_tests/test_i2c2_bus_recovery
	/tmp/rrc_fixed_tests/test_i2c2_bus_recovery
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/System \
	  tests/test_imu_startup_policy.c Hiwonder/System/imu_startup_policy.c \
	  Hiwonder/System/imu_mutex_retry.c \
	  -o /tmp/rrc_fixed_tests/test_imu_startup_policy
	/tmp/rrc_fixed_tests/test_imu_startup_policy
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Peripherals \
	  -I Third_Party/Fusion/Fusion tests/test_mpu6050.c \
	  Hiwonder/Peripherals/imu_mpu6050.c -o /tmp/rrc_fixed_tests/test_mpu6050
	/tmp/rrc_fixed_tests/test_mpu6050
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Peripherals \
	  tests/test_qmi8658.c Hiwonder/Peripherals/qmi8658.c -lm \
	  -o /tmp/rrc_fixed_tests/test_qmi8658
	/tmp/rrc_fixed_tests/test_qmi8658
	python3 tests/test_imu_sample_e2e.py
	python3 tests/test_imu_optional_features.py
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Peripherals \
	  tests/test_encoder_count.c Hiwonder/Peripherals/encoder_count.c \
	  -o /tmp/rrc_fixed_tests/test_encoder_count
	/tmp/rrc_fixed_tests/test_encoder_count
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Peripherals \
	  tests/test_motor_watchdog.c Hiwonder/Peripherals/motor_watchdog.c \
	  -o /tmp/rrc_fixed_tests/test_motor_watchdog
	/tmp/rrc_fixed_tests/test_motor_watchdog
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Peripherals \
	  tests/test_buzzer_distress.c Hiwonder/Peripherals/buzzer.c \
	  -o /tmp/rrc_fixed_tests/test_buzzer_distress
	/tmp/rrc_fixed_tests/test_buzzer_distress
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Peripherals \
	  tests/test_battery_shutdown.c Hiwonder/Peripherals/battery_shutdown.c \
	  -o /tmp/rrc_fixed_tests/test_battery_shutdown
	/tmp/rrc_fixed_tests/test_battery_shutdown
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -I Hiwonder/Peripherals \
	  tests/test_rgb_status.c Hiwonder/Peripherals/rgb_status_logic.c \
	  Hiwonder/Peripherals/motor_watchdog.c \
	  -o /tmp/rrc_fixed_tests/test_rgb_status
	/tmp/rrc_fixed_tests/test_rgb_status
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -DPD10_PD11_HOST_DIAGNOSTIC -I tests/stubs -I Hiwonder/Peripherals \
	  tests/test_discrete_leds.c Hiwonder/Peripherals/discrete_leds.c \
	  -o /tmp/rrc_fixed_tests/test_discrete_leds
	/tmp/rrc_fixed_tests/test_discrete_leds
	python3 tests/test_indicator_gpio_config.py
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -I tests/stubs \
	  -I Hiwonder/Misc -I Hiwonder/Portings \
	  tests/test_packet_rx_recovery.c Hiwonder/Misc/packet.c Hiwonder/Misc/checksum.c -o /tmp/rrc_fixed_tests/test_packet_rx_recovery
	/tmp/rrc_fixed_tests/test_packet_rx_recovery
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter -DSERIAL_SERVO_DIAGNOSTICS -I tests/stubs \
	  -I Hiwonder/Misc -I Hiwonder/Portings -I Hiwonder/System -I Hiwonder/Peripherals \
	  tests/test_packet_servo_dispatch.c Hiwonder/Misc/packet.c Hiwonder/Misc/checksum.c \
	  Hiwonder/System/packet_servo_handle.c Hiwonder/Peripherals/serial_servo.c \
	  -o /tmp/rrc_fixed_tests/test_packet_servo_dispatch
	/tmp/rrc_fixed_tests/test_packet_servo_dispatch

clean:
	rm -rf $(BUILD_DIR)

# Deliberately no automatic flash target yet. First prove that the GCC image
# links correctly and inspect it before programming hardware.

-include $(DEPS)
