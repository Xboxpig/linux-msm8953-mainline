#!/bin/bash
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
base=$(cd "$d/../.." && pwd)
k=$base/linux-msm8953-mainline
cc=$base/toolchain/gcc-16.1.0-nolibc/aarch64-linux/bin/aarch64-linux-
out=$d/../linux-build
args=(-C "$k" O="$d/obj" ARCH=arm64 CROSS_COMPILE="$cc" LOCALVERSION=+ -j"$(nproc)" PYTHON3='python3 -S')
if [ ! -f "$d/obj/scripts/module.lds" ]; then
    mkdir -p "$d/obj"
    cp -a --reflink=auto "$out/." "$d/obj/"
    make "${args[@]}" modules_prepare
fi
cmp "$d/obj/.config" "$out/.config"
cp "$out/vmlinux.symvers" "$d/obj/Module.symvers"
make "${args[@]}" M="$d" modules
modprobe --show-modversions "$d/tb8703n_vcm.ko" | awk '
NR==FNR { crc[$2]=$1; next }
{ count++; if (crc[$2]!=$1) { print "CRC mismatch", $2; bad=1 } }
END { if (!count || bad) exit 1; print count, "matching kernel symbol versions" }
' "$out/vmlinux.symvers" -
modinfo -F vermagic "$d/tb8703n_vcm.ko"
sha256sum "$d/tb8703n_vcm.ko"
