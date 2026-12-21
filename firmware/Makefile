# Run from firmware/ with make, or use python firmware/build.py at repository root.
# No programmer, reset, debug connection or serial port is used.
PYTHON ?= python
TOOL := arm-none-eabi-
OUT := build/arm
DEPS := $(OUT)/deps
TEMPLATES := $(DEPS)/g4/Source/Templates
CPU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS := -std=c11 -O2 -g -ffunction-sections -fdata-sections -fno-common \
          -Wall -Wextra -Werror -DSTM32G474xx -DUSER_VECT_TAB_ADDRESS \
          -Icore -Iboard -I../config \
          -isystem $(DEPS)/hal/Inc -isystem $(DEPS)/g4/Include \
          -isystem $(DEPS)/core/CMSIS/Core/Include
SOURCES := main.c $(sort $(wildcard board/*.c core/*.c)) \
           $(TEMPLATES)/system_stm32g4xx.c $(TEMPLATES)/gcc/startup_stm32g474xx.s
LINK := -Tboard/stm32g474re.ld --specs=nano.specs -nostartfiles $(LOCAL_LIB) \
        -Wl,--gc-sections,--print-memory-usage,--fatal-warnings,-Map=$(OUT)/gimbal.map -lm

.PHONY: all compile
all:
	$(PYTHON) build.py

compile:
	$(TOOL)gcc $(CPU) $(CFLAGS) $(SOURCES) $(LINK) -o $(OUT)/gimbal.elf
	$(TOOL)objcopy -O binary $(OUT)/gimbal.elf $(OUT)/gimbal.bin
	$(TOOL)size $(OUT)/gimbal.elf
