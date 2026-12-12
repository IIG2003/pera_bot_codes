FQBN       := esp32:esp32:esp32cam:PartitionScheme=min_spiffs
PORT       ?= /dev/ttyUSB0
INC_DIR    := $(abspath ../common)
CFLAGS     := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR)"
CFLAGS_BT  := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR) -DENABLE_BT=1 -DENABLE_ESPNOW=0"
CFLAGS_OFF := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR) -DENABLE_BT=0 -DENABLE_ESPNOW=0"

.PHONY: build flash build-bt flash-bt build-comp flash-comp ota

build:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS) .

flash:
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS) .

build-bt:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS_BT) .

flash-bt:
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS_BT) .

build-comp:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS_OFF) .

flash-comp:
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS_OFF) .

ota:
	python3 ../ota_flash.py esp
