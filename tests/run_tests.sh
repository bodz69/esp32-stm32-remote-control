#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PROTO_BIN="$(mktemp)"
CONTROL_BIN="$(mktemp)"
trap 'rm -f "$PROTO_BIN" "$CONTROL_BIN"' EXIT

COMMON_INC="$ROOT/firmware/stm32_controller/Core/Inc"
COMMON_SRC="$ROOT/firmware/stm32_controller/Core/Src"

# Protocol, CRC and UART parser tests.
gcc -std=c11 -Wall -Wextra -Werror \
  -I"$COMMON_INC" \
  "$COMMON_SRC/remote_protocol.c" \
  "$ROOT/tests/test_protocol.c" \
  -o "$PROTO_BIN"
"$PROTO_BIN"

# STM32 safety state-machine tests.
gcc -std=c11 -Wall -Wextra -Werror \
  -I"$ROOT/tests/stubs" \
  -I"$COMMON_INC" \
  "$COMMON_SRC/remote_protocol.c" \
  "$COMMON_SRC/vehicle_control.c" \
  "$ROOT/tests/stubs/stub_hal.c" \
  "$ROOT/tests/test_vehicle_control.c" \
  -o "$CONTROL_BIN"
"$CONTROL_BIN"
