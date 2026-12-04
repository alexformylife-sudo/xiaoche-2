#!/usr/bin/env bash
set -euo pipefail
expected=0de73f553dde0feadf277653d2e912d82e435f10
repo=$(cd "${1:?clean checkout path required}" && pwd -P)
out=$(realpath -m "${2:?fresh out-of-tree output path required}")
[[ "$out" != "$repo" && "$out" != "$repo/"* && ! -e "$out" ]]
cc=${ARM_CC:-arm-none-eabi-gcc}
size=${ARM_SIZE:-arm-none-eabi-size}
readelf=${ARM_READELF:-arm-none-eabi-readelf}
nm=${ARM_NM:-arm-none-eabi-nm}
cd "$repo"
test "$(git rev-parse HEAD)" = "$expected"
test -z "$(git status --porcelain=v1 --untracked-files=all)"
mkdir -p "$out"
exec > >(tee "$out/build.log") 2>&1
set -x
git rev-parse HEAD HEAD^{tree}
"$cc" --version
"$cc" -dumpmachine | grep -Fx arm-none-eabi
"$cc" -print-file-name=nano.specs
"$cc" -print-file-name=nosys.specs
target=(-mcpu=cortex-m3 -mthumb -mfloat-abi=soft)
defs=(-DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xB)
inc=(-ICore/Inc -IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy -IDrivers/STM32F1xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F1xx/Include -IDrivers/CMSIS/Include)
mapfile -t sources < <(git ls-files 'Core/Src/*.c' 'Drivers/STM32F1xx_HAL_Driver/Src/*.c' 'Core/Startup/*.s')
test "${#sources[@]}" -gt 0
objects=()
for f in "${sources[@]}"; do
    obj="$out/obj/${f%.*}.o"
    mkdir -p "$(dirname "$obj")"
    if [[ "$f" == *.s ]]; then
        "$cc" "${target[@]}" "${defs[@]}" "${inc[@]}" -x assembler-with-cpp -c "$f" -o "$obj"
    else
        "$cc" "${target[@]}" "${defs[@]}" "${inc[@]}" -std=gnu11 -O0 -g3 -ffunction-sections -fdata-sections -Wall -fstack-usage --specs=nano.specs -c "$f" -o "$obj"
    fi
    objects+=("$obj")
done
"$cc" "${target[@]}" --specs=nosys.specs --specs=nano.specs -T STM32F103C8TX_FLASH.ld -Wl,--gc-sections,-Map="$out/firmware.map",--cref,--print-memory-usage -static -o "$out/firmware.elf" "${objects[@]}" -Wl,--start-group -lc -lm -Wl,--end-group
"$size" "$out/firmware.elf"
"$readelf" -h "$out/firmware.elf" | tee "$out/elf-header.txt"
grep -Eq 'Machine:[[:space:]]+ARM$' "$out/elf-header.txt"
grep -Eq 'Type:[[:space:]]+EXEC' "$out/elf-header.txt"
"$readelf" -A "$out/firmware.elf" | tee "$out/elf-attrs.txt"
grep -Eq 'Tag_CPU_name:[[:space:]]+"(7-M|Cortex-M3)"$' "$out/elf-attrs.txt"
grep -Eq 'Tag_CPU_arch:[[:space:]]+v7(-M)?$' "$out/elf-attrs.txt"
grep -Eq 'Tag_CPU_arch_profile:[[:space:]]+Microcontroller$' "$out/elf-attrs.txt"
grep -Eq 'Tag_THUMB_ISA_use:[[:space:]]+Thumb-2$' "$out/elf-attrs.txt"
"$nm" --defined-only "$out/firmware.elf" | tee "$out/elf-symbols.txt"
awk '$3 == "Reset_Handler" { a=1 } $3 == "main" { b=1 } END { exit !(a && b) }' "$out/elf-symbols.txt"
"$nm" -u "$out/firmware.elf" | tee "$out/elf-undefined.txt"
test ! -s "$out/elf-undefined.txt"
sha256sum "$out/firmware.elf"
test -z "$(git status --porcelain=v1 --untracked-files=all)"
printf '%s\n' 'PASS: complete Cortex-M3 GNU firmware compile/link (no flash/hardware run)'
