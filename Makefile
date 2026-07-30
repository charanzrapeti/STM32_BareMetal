# =========================
# Project
# =========================
PROJECT = firmware
BUILD_DIR = Bin

# =========================
# Toolchain
# =========================
CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE    = arm-none-eabi-size

# =========================
# MCU
# =========================
MCU = -mcpu=cortex-m3 -mthumb

# =========================
# Paths
# =========================
CMSIS_INC = CMSIS/Include
DEVICE_INC = CMSIS/Device/ST/STM32F1xx/Include
CORE_INC   = Core/Inc

STARTUP_DIR = startup
CORE_SRC    = Core/Src

# =========================
# Flags
# =========================
CFLAGS = $(MCU) -O0 -g \
         -ffreestanding -nostdlib \
         -fdata-sections -ffunction-sections \
         -DSTM32F103xB \
         -I$(CMSIS_INC) \
         -I$(DEVICE_INC) \
         -I$(CORE_INC)

# =========================
# Linker script
# =========================
LDSCRIPT = $(STARTUP_DIR)/STM32F103C8TX_FLASH.ld

LDFLAGS = $(MCU) \
          -T $(LDSCRIPT) \
          -nostdlib \
          -nostartfiles \
          -nodefaultlibs \
          -Wl,--gc-sections \
          -Wl,-Map=$(MAP_FILE)

# =========================
# Source files
# =========================
SRCS = \
$(CORE_SRC)/main.c \
$(CORE_SRC)/uart.c \
$(CORE_SRC)/usb_cdc.c \
$(CORE_SRC)/system_stm32f1xx.c \
$(STARTUP_DIR)/startup_stm32f103c8tx.s

# =========================
# Output
# =========================
TARGET = $(BUILD_DIR)/$(PROJECT).elf
MAP_FILE = $(BUILD_DIR)/$(PROJECT).map

# =========================
# Build rules
# =========================
.PHONY: all build flash clean

all: $(TARGET)

build: all

$(BUILD_DIR):
	mkdir -p $@

$(TARGET): $(SRCS) | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SRCS) $(LDFLAGS) -o $@
	$(SIZE) $@

# =========================
# Flash (ST-Link required)
# =========================
flash: $(TARGET)
	st-flash write $(TARGET) 0x8000000

# =========================
# Clean
# =========================
clean:
	rm -rf $(BUILD_DIR)
