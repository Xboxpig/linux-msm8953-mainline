#!/bin/bash
# Build TB8703N M248 using the M246 configuration.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=$(cd "$here/../.." && pwd)
: "${1:?usage: build-kernel.sh NEW_OUTPUT_DIRECTORY}"
cc=${CROSS_COMPILE:-$src/../toolchain/gcc-16.1.0-nolibc/aarch64-linux/bin/aarch64-linux-}
fw=${FIRMWARE_DIR:-$src/../../los23/vendor/lenovo/msm8953-common/proprietary/vendor/firmware}
fw=$(realpath "$fw")
"${cc}gcc" --version | head -n 1
(cd "$fw" && sha256sum -c "$here/../m246/firmware.sha256")
mkdir -- "$1"
out=$(realpath "$1")
config="$src/m0-initramfs/tb8703n.config"
if [[ -f "$src/../private/host/tb8703n.config" ]]; then
    config="$src/../private/host/tb8703n.config"
fi
cp "$config" "$out/.config"
export TZ=UTC KBUILD_BUILD_USER=root KBUILD_BUILD_HOST=tb8703n
if [[ -f "$src/../private/host/build-host" ]]; then
    KBUILD_BUILD_HOST=$(cat "$src/../private/host/build-host")
fi
# The incremental build kept the default cpio from Aug 19. Only the final
# UTS header carried the build number and time, not init/utsversion-tmp.h.
kmake() {
    make -C "$src" O="$out" ARCH=arm64 CROSS_COMPILE="$cc" LOCALVERSION=+ \
        CONFIG_EXTRA_FIRMWARE_DIR="$fw" PYTHON3='python3 -S' -j"$(nproc)" \
        'KBUILD_BUILD_VERSION=$(if $(filter include/generated/utsversion.h,$@),65)' \
        'KBUILD_BUILD_TIMESTAMP=$(if $(filter include/generated/utsversion.h,$@),Thu Aug 20 14:32:37 UTC 2026,$(if $(filter usr/initramfs_data.cpio,$@),2026-08-19 02:36:59 UTC))' \
        "$@"
}
kmake olddefconfig
kmake Image.gz qcom/msm8953-lenovo-tb8703n.dtb
(cd "$out" && sha256sum arch/arm64/boot/Image.gz arch/arm64/boot/dts/qcom/msm8953-lenovo-tb8703n.dtb)
