FQBN    := esp32:esp32:esp32
PORT    ?= /dev/cu.usbserial-0001
INC_DIR := $(abspath ../common)
CFLAGS  := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR)"

.PHONY: build flash

build:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS) .

flash:
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS) .
