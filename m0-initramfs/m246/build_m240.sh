#!/bin/bash
# Combine the verified kernel and DTB with the Android ramdisk from the tagged input.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
M0=$(dirname "$here")
LOS=${LOS:-$M0/../../../los23}
MKBOOTIMG=${MKBOOTIMG:-$LOS/system/tools/mkbootimg/mkbootimg.py}
KOUT=${1:?usage: build_m240.sh KERNEL_OUTPUT NEW_BOOT_IMAGE}/arch/arm64/boot
OUT=${2:?missing M240 output path}
[ ! -e "$OUT" ] && [ ! -L "$OUT" ] || { echo "Output exists: $OUT" >&2; exit 1; }
[ -x "$MKBOOTIMG" ] || { echo "Missing mkbootimg: $MKBOOTIMG" >&2; exit 1; }

[ -s "$KOUT/Image.gz" ] || { echo "FATAL: new Image.gz missing"; exit 1; }
[ -s "$KOUT/dts/qcom/msm8953-lenovo-tb8703n.dtb" ] || { echo "FATAL: DTB missing"; exit 1; }

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

# The tag holds the original ramdisk with all its concatenated cpio segments.
source_name=tb8703n-m237-dcs9f-bl-boot.img
BASEIMG="$WORK/$source_name"
repo=$(dirname "$M0")
if [ -n "${M237_IMAGE:-}" ]; then
    cp -- "$M237_IMAGE" "$BASEIMG"
else
    git -C "$repo" -c safe.directory="$repo" show "tb8703n-m246:m0-initramfs/$source_name" > "$BASEIMG" || {
        echo "Missing tb8703n-m246 tag. Supply M237_IMAGE or fetch the tag." >&2
        exit 1
    }
fi
(cd "$WORK" && sha256sum -c --ignore-missing "$here/boot.sha256")

python3 - "$BASEIMG" "$WORK" <<'EOF'
import struct, sys
img, work = sys.argv[1], sys.argv[2]
f = open(img,'rb').read()
assert f[:8] == b'ANDROID!'
ks, ka, rs, ra, ss, sa, tags, page = struct.unpack('<8I', f[8:40])
cmdline = f[64:64+512].rstrip(b'\0')
ko = page
ro = ko + ((ks+page-1)//page)*page
open(work+'/ramdisk.gz','wb').write(f[ro:ro+rs])
open(work+'/cmdline.txt','wb').write(cmdline)
EOF

cat "$KOUT/Image.gz" "$KOUT/dts/qcom/msm8953-lenovo-tb8703n.dtb" > "$WORK/kernel.bin"

# Guard 1: full production marker chain, no vboost leak.
for M in "TB8703N-OC4: sdcc1 200 MHz HS200 row present" \
         "TB8703N-OC2: CPR OC extension" \
         "TB8703N-OC1: gfx3d OC ftbl rows 760/800" \
         "TB8703N-D3E: M201D CLK_IGNORE_UNUSED flags disabled" \
         "TB8703N-M221: latch fence" \
         "TB8703N-M228" \
         "TB8703N-M229: PMI8950 qpnp v1 torch ready" \
         "TB8703N-M235: camss vfe genpd refcount fix active" \
         "TB8703N-M237: DCS 0x9F brightness %u -> panel %u accepted"; do
	zcat "$WORK/kernel.bin" 2>/dev/null | grep -qa "$M" || {
		echo "FATAL: kernel marker lost: $M"; exit 1; }
done
for BAD in "TB8703N-V1" "TB8703N-V2"; do
	zcat "$WORK/kernel.bin" 2>/dev/null | grep -qa "$BAD" && {
		echo "FATAL: vboost marker leaked: $BAD"; exit 1; }
done
echo "kernel markers: production chain present, V1/V2 absent"

# Guard 2: camera drivers still in the kernel.
for M in "sony,imx219" "ovti,ov02a10" "qcom,msm8953-camss"; do
	zcat "$WORK/kernel.bin" 2>/dev/null | grep -qa "$M" || {
		echo "FATAL: camera driver string missing: $M"; exit 1; }
done
echo "camera drivers: imx219 + ov02a10 + camss compiled in"

# Guard 3 (M240 attributable change): dma-buf heap + udmabuf code present.
for M in "system_heap" "udmabuf" "dma_heap"; do
	zcat "$WORK/kernel.bin" 2>/dev/null | grep -qa "$M" || {
		echo "FATAL: M240 dma-buf heap string missing: $M"; exit 1; }
done
echo "M240: dma-buf heaps + udmabuf compiled in"

RDSIZE=$(stat -c%s "$WORK/ramdisk.gz")
[ "$RDSIZE" -lt 33554432 ] || { echo "G1-RAMDISK-SIZE FAIL: $RDSIZE"; exit 1; }

"$MKBOOTIMG" --kernel "$WORK/kernel.bin" --ramdisk "$WORK/ramdisk.gz" \
  --base 0x80000000 --kernel_offset 0x8000 --ramdisk_offset 0x1000000 \
  --tags_offset 0x100 --pagesize 2048 \
  --cmdline "$(cat "$WORK/cmdline.txt")" -o "$OUT"
IMGSIZE=$(stat -c%s "$OUT")
[ "$IMGSIZE" -lt 49283072 ] || { echo "G1-IMAGE-SIZE FAIL: $IMGSIZE"; exit 1; }
ls -la "$OUT"
sha256sum "$BASEIMG" "$OUT"
echo "ramdisk: $RDSIZE bytes VERBATIM from m237; cmdline VERBATIM; image $IMGSIZE bytes"
