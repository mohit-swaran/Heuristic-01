# Standalone bare-metal Sector 0 Bootloader Makefile (STM32F411CEUx)
# Usage: make -C Bootloader

CUBE_GCC_DIR := $(firstword $(wildcard \
  /opt/st/stm32cubeide*/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin \
  $(HOME)/st/stm32cubeide*/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin \
  /opt/STM32CubeIDE*/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin \
  $(HOME)/STM32CubeIDE*/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin \
  $(HOME)/st/stm32cubeclt*/GNU-tools-for-STM32/bin \
  /opt/st/stm32cubeclt*/GNU-tools-for-STM32/bin \
))
ifneq ($(shell which arm-none-eabi-gcc 2>/dev/null),)
  PREFIX ?= arm-none-eabi-
else ifneq ($(CUBE_GCC_DIR),)
  PREFIX ?= $(CUBE_GCC_DIR)/arm-none-eabi-
else
  PREFIX ?= arm-none-eabi-
endif

CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

BUILD_DIR := build
TARGET    := $(BUILD_DIR)/bootloader

INCLUDES := \
  -I../Core/Inc \
  -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include \
  -I../Drivers/CMSIS/Include

CFLAGS := \
  -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
  -DSTM32F411xE -Os -std=gnu11 -Wall -Wextra \
  -ffunction-sections -fdata-sections -fno-builtin \
  $(INCLUDES)

ASFLAGS := -mcpu=cortex-m4 -mthumb -x assembler-with-cpp

LDFLAGS := \
  -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
  -TSTM32F411CEUX_BL.ld -nostdlib -nostartfiles \
  -Wl,--gc-sections,-Map=$(TARGET).map

SRCS_C := Src/main.c
SRCS_S := Src/startup_stm32f411ceux_bl.s

OBJS := $(BUILD_DIR)/main.o $(BUILD_DIR)/startup_stm32f411ceux_bl.o

.PHONY: all clean check-tool

all: check-tool $(TARGET).bin

check-tool:
	@command -v $(CC) >/dev/null 2>&1 || { \
	  echo "ERROR: arm-none-eabi-gcc not found in PATH or /opt/st/stm32cubeide_*/..."; \
	  echo "Install gcc-arm-none-eabi or pass PREFIX=/path/to/arm-none-eabi-"; \
	  exit 1; \
	}

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/main.o: Src/main.c ../Core/Inc/ota_proto.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/startup_stm32f411ceux_bl.o: Src/startup_stm32f411ceux_bl.s | $(BUILD_DIR)
	$(CC) $(ASFLAGS) -c $< -o $@

$(TARGET).elf: $(OBJS) STM32F411CEUX_BL.ld
	$(CC) $(OBJS) $(LDFLAGS) -lgcc -o $@
	$(SIZE) $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@
	@BYTES=$$(wc -c < $@); \
	 echo "Bootloader binary size: $$BYTES / 16384 bytes"; \
	 if [ $$BYTES -gt 16384 ]; then \
	   echo "ERROR: Bootloader exceeds 16 KB Sector 0 limit!"; \
	   exit 1; \
	 fi

clean:
	rm -rf $(BUILD_DIR)
