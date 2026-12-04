# Build + flash for the posture collar (STM32L452RCT6), no IDE needed.
#
#   make                 build the real firmware      -> build/posture.bin
#   make bringup         build the board test         -> build-bringup/bringup.bin
#   make flash           build + flash the real firmware over uart
#   make flash-bringup   build + flash the board test over uart
#   make monitor         watch the debug uart
#   make test            run the posture math on this computer (no board needed)
#   make clean
#
# The uart adapter is found automatically. To pick one: make flash PORT=/dev/cu.usbserial-XXXX

TOOLCHAIN ?= $(HOME)/toolchains/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi/bin/
CC      = $(TOOLCHAIN)arm-none-eabi-gcc
OBJCOPY = $(TOOLCHAIN)arm-none-eabi-objcopy
SIZE    = $(TOOLCHAIN)arm-none-eabi-size

PORT ?=

ifdef BRINGUP
BUILD  = build-bringup
NAME   = bringup
DEFS  += -DBRINGUP
else
BUILD  = build
NAME   = posture
endif

HAL = Drivers/STM32L4xx_HAL_Driver

# only the HAL modules this board uses
HAL_SRCS = $(addprefix $(HAL)/Src/stm32l4xx_hal, \
	.c _cortex.c _rcc.c _rcc_ex.c _gpio.c _pwr.c _pwr_ex.c \
	_flash.c _flash_ex.c _flash_ramfunc.c _i2c.c _i2c_ex.c \
	_adc.c _adc_ex.c _uart.c _uart_ex.c _dma.c _exti.c)

APP_SRCS = \
	Core/Src/main.c \
	Core/Src/stm32l4xx_it.c \
	Core/Src/syscalls.c \
	Core/Src/system_stm32l4xx.c \
	Core/Src/bringup.c \
	firmware/app.c \
	firmware/imu.c

ASM_SRCS = Core/Startup/startup_stm32l452xx.s
LDSCRIPT = STM32L452RCTx_FLASH.ld

INCS = -ICore/Inc -Ifirmware -I$(HAL)/Inc \
	-IDrivers/CMSIS/Device/ST/STM32L4xx/Include -IDrivers/CMSIS/Include

# USER_VECT_TAB_ADDRESS makes startup point the interrupt table at our flash,
# needed when the bootloader starts us right after flashing
DEFS += -DSTM32L452xx -DUSE_HAL_DRIVER -DUSER_VECT_TAB_ADDRESS

MCU    = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS = $(MCU) $(DEFS) $(INCS) -std=gnu11 -Os -g3 -Wall \
	-ffunction-sections -fdata-sections -MMD -MP
LDFLAGS = $(MCU) -T$(LDSCRIPT) -specs=nano.specs -specs=nosys.specs \
	-u _printf_float -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
	-Wl,-Map=$(BUILD)/$(NAME).map -lc -lm

OBJS = $(addprefix $(BUILD)/, $(APP_SRCS:.c=.o) $(HAL_SRCS:.c=.o) $(ASM_SRCS:.s=.o))

.PHONY: all bringup flash flash-bringup monitor test clean

all: $(BUILD)/$(NAME).bin

bringup:
	@$(MAKE) --no-print-directory BRINGUP=1 all

flash: $(BUILD)/$(NAME).bin
	@tools/flash.sh $(BUILD)/$(NAME).bin $(PORT)

flash-bringup:
	@$(MAKE) --no-print-directory BRINGUP=1 flash

monitor:
	@python3 tools/monitor.py $(PORT)

$(BUILD)/$(NAME).bin: $(BUILD)/$(NAME).elf
	@$(OBJCOPY) -O binary $< $@
	@$(SIZE) $<
	@echo "built $@"

$(BUILD)/$(NAME).elf: $(OBJS) $(LDSCRIPT)
	@echo "  LD  $@"
	@$(CC) $(OBJS) $(LDFLAGS) -o $@

# main.c prints the build time at start-up, so rebuild it whenever our code changes
$(BUILD)/Core/Src/main.o: $(wildcard firmware/*.c firmware/*.h Core/Src/bringup.c)

# warnings turned up for our own code, not ST's
$(BUILD)/firmware/%.o $(BUILD)/Core/Src/main.o $(BUILD)/Core/Src/bringup.o: CFLAGS += -Wextra

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	@echo "  CC  $<"
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(dir $@)
	@echo "  AS  $<"
	@$(CC) $(MCU) -c $< -o $@

# run the posture math on this computer against a simulated wearer
test:
	@mkdir -p build
	@cc -O1 -Wall -Wextra -Itest/host -Ifirmware -o build/sim_posture test/sim_posture.c -lm
	@build/sim_posture > build/sim_posture.log; rc=$$?; \
		grep -v -E '^(calibrat|note:|new baseline|saved baseline|no saved baseline|\[|MONITORING|TIMING|ALERTING|MUTED|CALIBRATING|LOW_BATT)' build/sim_posture.log; exit $$rc

clean:
	rm -rf build build-bringup

-include $(OBJS:.o=.d)
