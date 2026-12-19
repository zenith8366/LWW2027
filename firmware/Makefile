# firmware/Makefile — STM32F405RGT6（Cortex-M4F, 168 MHz）
#
# 依赖：
#   1) arm-none-eabi-gcc 工具链
#   2) STM32CubeF4 固件包（含 HAL 与 CMSIS），路径用 CUBE_DIR 指定
#   3) 链接脚本与启动文件：建议先用 CubeMX 生成工程（配上本目录的 Core/Inc|Src），
#      再把本 Makefile 指向 CubeMX 生成的 STM32F405RGTx_FLASH.ld 与 startup_stm32f405xx.s
#
# 用法：
#   make CUBE_DIR=/opt/STM32CubeF4
#   make CUBE_DIR=... flash     # 需要 st-flash 或 openocd
#
# 说明：CubeMX 生成后，本 Makefile 只是"能编译"的最小骨架；
#      正式开发仍建议用 CubeMX 自带的 Makefile/CMake，把本目录源码挂进去。

TARGET   = firmware
BUILD    = build
CUBE_DIR ?= /opt/STM32CubeF4

PREFIX   = arm-none-eabi-
CC       = $(PREFIX)gcc
AS       = $(PREFIX)gcc -x assembler-with-cpp
OBJCOPY  = $(PREFIX)objcopy
SIZE     = $(PREFIX)size

HAL_DIR  = $(CUBE_DIR)/Drivers/STM32F4xx_HAL_Driver
CMSIS_DIR= $(CUBE_DIR)/Drivers/CMSIS
DEV_DIR  = $(CMSIS_DIR)/Device/ST/STM32F4xx

LDSCRIPT ?= $(CURDIR)/STM32F405RGTx_FLASH.ld
STARTUP  ?= $(DEV_DIR)/Source/Templates/gcc/startup_stm32f405xx.s

CPU      = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS     = -DUSE_HAL_DRIVER -DSTM32F405xx
INCS     = -ICore/Inc \
           -I$(HAL_DIR)/Inc \
           -I$(HAL_DIR)/Inc/Legacy \
           -I$(DEV_DIR)/Include \
           -I$(CMSIS_DIR)/Include
CFLAGS   = $(CPU) $(DEFS) $(INCS) -Og -g3 -std=gnu11 -Wall -Wextra \
           -ffunction-sections -fdata-sections
LDFLAGS  = $(CPU) -T$(LDSCRIPT) --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map

SRCS  = Core/Src/main.c Core/Src/proto.c Core/Src/motor.c Core/Src/drive.c
SRCS += $(HAL_DIR)/Src/stm32f4xx_hal.c \
        $(HAL_DIR)/Src/stm32f4xx_hal_cortex.c \
        $(HAL_DIR)/Src/stm32f4xx_hal_gpio.c \
        $(HAL_DIR)/Src/stm32f4xx_hal_rcc.c \
        $(HAL_DIR)/Src/stm32f4xx_hal_tim.c \
        $(HAL_DIR)/Src/stm32f4xx_hal_tim_ex.c \
        $(HAL_DIR)/Src/stm32f4xx_hal_uart.c \
        $(HAL_DIR)/Src/stm32f4xx_hal_iwdg.c
ASMS  = $(STARTUP)

OBJS  = $(addprefix $(BUILD)/,$(notdir $(SRCS:.c=.o)))
OBJS += $(addprefix $(BUILD)/,$(notdir $(ASMS:.s=.o)))

vpath %.c Core/Src $(HAL_DIR)/Src
vpath %.s $(dir $(STARTUP))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD)/%.o: %.s | $(BUILD)
	$(AS) -c $(CFLAGS) $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS) $(LDSCRIPT) | $(BUILD)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary -S $< $@

$(BUILD):
	mkdir -p $(BUILD)

flash: $(BUILD)/$(TARGET).bin
	st-flash write $< 0x8000000 || openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
	  -c "program $< 0x08000000 verify reset exit"

clean:
	rm -rf $(BUILD)

.PHONY: all flash clean
