BUILD_DIR := build
TARGET    := perabots_stm32h7
ELF       := $(BUILD_DIR)/$(TARGET).elf
BIN       := $(BUILD_DIR)/$(TARGET).bin

.PHONY: all build flash ota ota-esp dfu reset probe test ir clean

all: build

build:
	cmake -B $(BUILD_DIR) -G Ninja -DCMAKE_BUILD_TYPE=Release
	cmake --build $(BUILD_DIR)

flash: build
	openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
		-c "program $(ELF) verify reset exit"

ota: build
	python3 /Users/kenura/projects/perabots/ota_flash.py stm32 --no-build

ota-esp:
	python3 /Users/kenura/projects/perabots/ota_flash.py esp

dfu: build
	dfu-util -a 0 -s 0x08000000:leave -D $(BIN)

reset:
	openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
		-c "init; reset run; exit"

probe:
	openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
		-c "init; reset halt; flash probe 0; reset run; exit"

test:
	./test_board.sh

ir:
	python3 monitor_ir.py

clean:
	rm -rf $(BUILD_DIR)
