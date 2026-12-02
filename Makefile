# PeraBot STM32H743VIT6 firmware
#   make          build build/perabot_h7.elf / .hex / .bin
#   make flash    upload through the ST-Link with OpenOCD
#   make clean

TARGET  = perabot_h7
BUILD   = build
PREFIX  = arm-none-eabi-
CC      = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size

HAL = Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal

C_SOURCES = \
  Core/Src/main.c \
  Core/Src/ir_array.c \
  Core/Src/system_stm32h7xx.c \
  $(HAL).c \
  $(HAL)_cortex.c \
  $(HAL)_rcc.c \
  $(HAL)_rcc_ex.c \
  $(HAL)_gpio.c \
  $(HAL)_pwr.c \
  $(HAL)_pwr_ex.c \
  $(HAL)_adc.c \
  $(HAL)_adc_ex.c \
  $(HAL)_dma.c \
  $(HAL)_dma_ex.c \
  $(HAL)_mdma.c \
  $(HAL)_exti.c \
  $(HAL)_flash.c \
  $(HAL)_flash_ex.c \
  $(HAL)_hsem.c

ASM_SOURCES = Core/Startup/startup_stm32h743xx.s

MCU  = -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
DEFS = -DUSE_HAL_DRIVER -DSTM32H743xx
INCS = -ICore/Inc \
       -IDrivers/STM32H7xx_HAL_Driver/Inc \
       -IDrivers/CMSIS_Device_H7/Include \
       -IDrivers/CMSIS_5/CMSIS/Core/Include

CFLAGS  = $(MCU) $(DEFS) $(INCS) -std=gnu11 -O2 -g3 -Wall -fdata-sections -ffunction-sections -MMD -MP
ASFLAGS = $(MCU) -x assembler-with-cpp -g3
LDFLAGS = $(MCU) -TSTM32H743VITX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
          -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments

OBJECTS = $(addprefix $(BUILD)/,$(notdir $(C_SOURCES:.c=.o))) \
          $(addprefix $(BUILD)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD)/%.o: %.s | $(BUILD)
	$(CC) -c $(ASFLAGS) $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJECTS) STM32H743VITX_FLASH.ld
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary -S $< $@

$(BUILD):
	mkdir -p $@

flash: $(BUILD)/$(TARGET).elf
	openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "adapter speed 1800" \
	        -c "program $< verify reset exit"

clean:
	rm -rf $(BUILD)

-include $(wildcard $(BUILD)/*.d)

.PHONY: all flash clean
