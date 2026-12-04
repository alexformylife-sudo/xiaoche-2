#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=$(cd "${1:?clean checkout}" && pwd)
sha=${2:?pinned SHA}
test "$(git -C "$src" rev-parse HEAD)" = "$sha"
test -z "$(git -C "$src" status --porcelain)"
temp=$(mktemp -d)
trap 'rm -rf "$temp"' EXIT
cd "$src"
opts=(-std=c11 -O2 -ffunction-sections -fdata-sections -DSTM32F103xB -DUSE_HAL_DRIVER -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast -Itests/control -ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include)
"${CC:-cc}" "${opts[@]}" "$here/trace.c" Core/Src/{Irtracking,Key,motor}.c -Wl,--gc-sections -o "$temp/trace"
for mode in 0 1 2; do "$temp/trace" "$mode"; done
