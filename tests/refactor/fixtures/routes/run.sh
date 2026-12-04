#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=$(cd "${1:?clean checkout}" && pwd)
sha=${2:?pinned SHA}
test "$(git -C "$src" rev-parse HEAD)" = "$sha"
test -z "$(git -C "$src" status --porcelain)"
temp=$(mktemp -d);trap 'rm -rf "$temp"' EXIT
cd "$src"
opts=(-std=c11 -O2 -ffunction-sections -fdata-sections -DSTM32F103xB -DUSE_HAL_DRIVER -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast -Itests/control -ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include)
if [[ "${PROJECT_P2B:-0}" == 1 ]]; then opts+=(-DPROJECT_P2B); fi
"${CC:-cc}" "${opts[@]}" -Dmain=FirmwareMain -c Core/Src/main.c -o "$temp/firmware-main.o"
"${CC:-cc}" "${opts[@]}" "$here/roads.c" "$temp/firmware-main.o" Core/Src/{road,Irtracking,Key,motor,Sonic,Servo}.c -Wl,--gc-sections -o "$temp/roads"
nm -S -g --defined-only "$temp/roads" | awk '$4=="road"{n++; if($2 !~ /^0*1$/ || $3!="D") fail=1} END {exit !(n==1&&!fail)}'
for mode in 0 1 {4..11} 13; do echo "case $mode"; timeout 2 "$temp/roads" "$mode"; done
