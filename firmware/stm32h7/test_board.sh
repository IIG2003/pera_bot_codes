#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"
ELF="build/perabots_stm32h7.elf"

if [[ ! -f "$ELF" ]]; then
  echo "ELF not found ($ELF). Run 'make flash' first."
  exit 1
fi

addr_of() {
  arm-none-eabi-nm "$ELF" | awk -v sym="$1" '$3 == sym { print "0x" $1; exit }'
}

ADDR_CLK=$(addr_of SystemCoreClock)
ADDR_TICK=$(addr_of uwTick)
ADDR_RX=$(addr_of g_vision_rx_count)
ADDR_OBJ=$(addr_of g_vision_obj)
ADDR_PATH=$(addr_of g_vision_path)
ADDR_DX=$(addr_of g_vision_obj_dx)
ADDR_LERR=$(addr_of g_vision_line_err)
GPIOA_ODR="0x58020014"

echo "=== STM32H743 Live Hardware & ESP32-CAM Link Test ==="
if ! OUT=$(openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
  -c "init" \
  -c "halt" \
  -c "echo \"CLK_VAL: [read_memory $ADDR_CLK 32 1]\"" \
  -c "echo \"TICK_1: [read_memory $ADDR_TICK 32 1]\"" \
  -c "echo \"RX_1: [read_memory $ADDR_RX 32 1]\"" \
  -c "echo \"ODR_1: [read_memory $GPIOA_ODR 32 1]\"" \
  -c "resume" \
  -c "sleep 650" \
  -c "halt" \
  -c "echo \"TICK_2: [read_memory $ADDR_TICK 32 1]\"" \
  -c "echo \"RX_2: [read_memory $ADDR_RX 32 1]\"" \
  -c "echo \"OBJ_VAL: [read_memory $ADDR_OBJ 8 1]\"" \
  -c "echo \"PATH_VAL: [read_memory $ADDR_PATH 8 1]\"" \
  -c "echo \"DX_VAL: [read_memory $ADDR_DX 16 1]\"" \
  -c "echo \"LERR_VAL: [read_memory $ADDR_LERR 16 1]\"" \
  -c "echo \"ODR_2: [read_memory $GPIOA_ODR 32 1]\"" \
  -c "resume" \
  -c "shutdown" 2>&1); then
  echo "[FAIL] Could not connect to ST-Link / STM32H743:"
  echo "$OUT" | grep -E "Error:|Warn :" || echo "$OUT"
  exit 1
fi

VOLT=$(echo "$OUT" | awk '/Target voltage:/ { print $NF }')
CLK=$(( $(echo "$OUT" | awk '/^CLK_VAL:/ { print $2 }') ))
T1=$(( $(echo "$OUT" | awk '/^TICK_1:/  { print $2 }') ))
T2=$(( $(echo "$OUT" | awk '/^TICK_2:/  { print $2 }') ))
RX1=$(( $(echo "$OUT" | awk '/^RX_1:/   { print $2 }') ))
RX2=$(( $(echo "$OUT" | awk '/^RX_2:/   { print $2 }') ))
OBJ=$(( $(echo "$OUT" | awk '/^OBJ_VAL:/ { print $2 }') ))
PTH=$(( $(echo "$OUT" | awk '/^PATH_VAL:/ { print $2 }') ))
DX_U=$(( $(echo "$OUT" | awk '/^DX_VAL:/ { print $2 }') ))
LE_U=$(( $(echo "$OUT" | awk '/^LERR_VAL:/ { print $2 }') ))
DX=$(( DX_U >= 32768 ? DX_U - 65536 : DX_U ))
LE=$(( LE_U >= 32768 ? LE_U - 65536 : LE_U ))
DT=$((T2 - T1))
DRX=$((RX2 - RX1))

OBJS=(NONE RED GREEN YELLOW BLUE)
PATHS=(STRAIGHT CURVE_LEFT CURVE_RIGHT LEFT_TURN RIGHT_TURN T_JUNCTION CROSS DEAD_END)

printf "Target Voltage   : %s V\n" "$VOLT"
printf "SystemCoreClock  : %d Hz (480.0 MHz)\n" "$CLK"
printf "SysTick Delta    : +%d ms (over 650 ms window)\n" "$DT"
printf "ESP32 UART Pkts  : %d total (+%d in 650 ms)\n" "$RX2" "$DRX"
printf "Live Vision      : Obj=%s (dX=%+d) | Path=%s (err=%+d)\n" \
       "${OBJS[$OBJ]:-$OBJ}" "$DX" "${PATHS[$PTH]:-$PTH}" "$LE"

[[ "$CLK" -eq 480000000 ]] && echo "[PASS] 480 MHz CPU clock locked" || echo "[FAIL] Expected 480 MHz"
[[ "$DT" -ge 500 && "$DT" -le 850 ]] && echo "[PASS] SysTick 1 ms timer running" || echo "[FAIL] SysTick stalled"
[[ "$DRX" -gt 0 ]] && echo "[PASS] Live ESP32-CAM -> STM32H743 UART2 link active!" || echo "[INFO] Waiting for ESP32-CAM on PD6 (RX) <- GPIO 13 (TX)"
