#!/bin/sh
# Builds the firmware of the ACwing ESC from the public sources of AM32:  ./build.sh KV POLES   (of the motor fitted)
#   build/ACwing_ESC_normal.bin, .hex     bootloader, firmware and settings, 32 KB from 0x08000000
#   build/ACwing_ESC_reversed.bin, .hex   the same with the direction of the motor reversed
# The sources and the compiler are fixed: the compiler is the one AM32 uses for its releases. AM32 is GPL-3.0.
set -eu
[ $# -eq 2 ] || { echo "usage: $0 KV POLES, as printed in the data sheet of the motor (POLES = magnets)" >&2; exit 2; }
cd "$(dirname "$0")"
AM32=c2e7fd70d5a10b6634eca35c711f03dc47a27c32            # 2.22, 2026-12-19
BOOT=a9f0672d694c0c23545d93bda97911f1d03dee22            # bootloader V20, 2026-12-19
GCC=xpack-arm-none-eabi-gcc-10.3.1-2.3
GCC_SHA256=559dcf1c2dfddac513110fe23da0ef254032c09967eaa901f075515d51818719
mkdir -p build

source_of() {  # repository, commit, folder
    [ -d "build/$3/.git" ] || git init -q "build/$3"
    git -C "build/$3" cat-file -e "$2^{commit}" 2>/dev/null || git -C "build/$3" fetch -q --depth 1 "https://github.com/am32-firmware/$1.git" "$2"
    git -C "build/$3" checkout -q --force "$2"
}
source_of AM32 $AM32 am32
source_of AM32-bootloader $BOOT boot

if [ -z "${ARM_SDK_PREFIX:-}" ]; then
    if [ ! -x "build/$GCC/bin/arm-none-eabi-gcc" ]; then
        curl -sSfL -o build/gcc.tar.gz "https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v${GCC#*gcc-}/$GCC-linux-x64.tar.gz"
        echo "$GCC_SHA256  build/gcc.tar.gz" | sha256sum -c --quiet
        tar xzf build/gcc.tar.gz -C build
        rm build/gcc.tar.gz
    fi
    ARM_SDK_PREFIX="../$GCC/bin/arm-none-eabi-"        # relative: make cannot handle the spaces of this folder
fi

# our target goes before the first one of the list
python3 - <<'P'
p = "build/am32/Inc/targets.h"
text = open(p, encoding="utf-8").read()
at = text.index("#ifdef AT32DEV_F421")
open(p, "w", encoding="utf-8").write(text[:at] + open("acwing_target.h", encoding="utf-8").read() + text[at:])
P
rm -rf build/am32/obj build/boot/obj
make -s -C build/am32 ACWING_ESC_F421 ARM_SDK_PREFIX="$ARM_SDK_PREFIX" > build/am32.log 2>&1 || { tail -20 build/am32.log; exit 1; }
make -s -C build/boot AM32_F421_BOOTLOADER_PB4 ARM_SDK_PREFIX="$ARM_SDK_PREFIX" > build/boot.log 2>&1 || { tail -20 build/boot.log; exit 1; }
python3 settings.py layout build/am32/Inc/eeprom.h build/am32/Inc/version.h
for way in normal reversed; do
    python3 settings.py image --kv "$1" --poles "$2" $([ $way = normal ] || echo --reversed) \
        build/boot/obj/AM32_F421_BOOTLOADER_PB4_V20.bin build/am32/obj/AM32_ACWING_ESC_F421_2.22.bin "build/ACwing_ESC_$way.bin"
    (cd build/am32 && "${ARM_SDK_PREFIX}objcopy" -I binary -O ihex --change-addresses 0x08000000 "../ACwing_ESC_$way.bin" "../ACwing_ESC_$way.hex")
done
