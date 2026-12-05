FQBN    := esp32:esp32:esp32cam:PartitionScheme=min_spiffs
PORT    ?= /dev/cu.usbserial-110
INC_DIR := $(abspath ../common)
CFLAGS  := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR)"

.PHONY: build flash ota

build:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS) .

flash:
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS) .

ota:
	python3 ../ota_flash.py esp
