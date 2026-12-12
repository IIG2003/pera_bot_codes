FQBN       := esp32:esp32:esp32cam:PartitionScheme=min_spiffs
# No default port on purpose: other USB serial devices (lab equipment) look the same, and flashing toggles their reset lines.
# make flash PORT=/dev/cu.usbserial-XXXX   (list: ls /dev/cu.usbserial-* /dev/ttyUSB*)
PORT       ?=
INC_DIR    := $(abspath ../common)
CFLAGS     := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR)"
CFLAGS_BT  := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR) -DENABLE_BT=1 -DENABLE_ESPNOW=0"
CFLAGS_OFF := --build-property "compiler.cpp.extra_flags=-I$(INC_DIR) -DENABLE_BT=0 -DENABLE_ESPNOW=0"

.PHONY: build flash build-bt flash-bt build-comp flash-comp ota check-port

check-port:
	@test -n "$(PORT)" || (echo "Set PORT, e.g. make flash PORT=/dev/cu.usbserial-110  (ls /dev/cu.usbserial-* /dev/ttyUSB*)"; exit 1)

build:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS) .

flash: check-port
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS) .

build-bt:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS_BT) .

flash-bt: check-port
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS_BT) .

build-comp:
	arduino-cli compile --fqbn $(FQBN) $(CFLAGS_OFF) .

flash-comp: check-port
	arduino-cli compile --upload -p $(PORT) --fqbn $(FQBN) $(CFLAGS_OFF) .

ota:
	python3 ../ota_flash.py esp
