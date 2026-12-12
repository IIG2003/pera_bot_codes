BUILD_DIR := build
TARGET    := perabots_stm32h7
ELF       := $(BUILD_DIR)/$(TARGET).elf
BIN       := $(BUILD_DIR)/$(TARGET).bin

.PHONY: all build flash build-auto flash-auto dfu dfu-auto ota ota-esp reset probe test ir clean

all: build

build:
	cmake -B $(BUILD_DIR) -G Ninja -DCMAKE_BUILD_TYPE=Release -DPB_COMPETITION_MODE=OFF
	cmake --build $(BUILD_DIR)

flash: build
	openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
		-c "program $(ELF) verify reset exit"

build-auto:
	cmake -B $(BUILD_DIR) -G Ninja -DCMAKE_BUILD_TYPE=Release -DPB_COMPETITION_MODE=ON
	cmake --build $(BUILD_DIR)

flash-auto: build-auto
	openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
		-c "program $(ELF) verify reset exit"

dfu: build
	dfu-util -a 0 -s 0x08000000:leave -D $(BIN)

dfu-auto: build-auto
	dfu-util -a 0 -s 0x08000000:leave -D $(BIN)

ota: build
	python3 ../ota_flash.py stm32 --no-build

ota-esp:
	python3 ../ota_flash.py esp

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
