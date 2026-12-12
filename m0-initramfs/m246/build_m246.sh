#!/bin/bash
# Flatten all concatenated newc segments, then install the current Android
# init scripts, camera provider and libraries. Preserve boot header and DTB.
set -eu
umask 022
here=$(cd "$(dirname "$0")" && pwd)
M0=$(dirname "$here")
LOS=${LOS:-$M0/../../../los23}
MKBOOTIMG=${MKBOOTIMG:-$LOS/system/tools/mkbootimg/mkbootimg.py}
BASEIMG=${1:?usage: build_m246.sh M240_BOOT_IMAGE NEW_BOOT_IMAGE}
OUT=${2:?missing M246 output path}
STAGE=${STAGE:-$LOS/autodev_runs/run-20260820-camera-hal3-gcam/c3-stage}
[ ! -e "$OUT" ] && [ ! -L "$OUT" ] || { echo "Output exists: $OUT" >&2; exit 1; }
[ -x "$MKBOOTIMG" ] || { echo "Missing mkbootimg: $MKBOOTIMG" >&2; exit 1; }

[ -s "$BASEIMG" ] || { echo "FATAL: m240 base image missing"; exit 1; }
[ -s "$here/m246-camera.xml" ] || { echo "FATAL: vintf fragment missing"; exit 1; }
[ -s "$here/m246-camera.rc" ] || { echo "FATAL: rc missing"; exit 1; }
[ -s "$STAGE/vendor-bin-hw/android.hardware.camera.provider@2.4-service_64" ] || { echo "FATAL: provider binary missing"; exit 1; }
[ -s "$STAGE/vendor-lib64/libcamera.so" ] || { echo "FATAL: libcamera stage missing"; exit 1; }
[ -s "$STAGE/ipa_soft_simple.so" ] || { echo "FATAL: IPA module missing"; exit 1; }

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

# --- split the boot image ---
python3 - "$BASEIMG" "$WORK" <<'EOF'
import struct, sys
img, work = sys.argv[1], sys.argv[2]
f = open(img,'rb').read()
assert f[:8] == b'ANDROID!'
ks, ka, rs, ra, ss, sa, tags, page = struct.unpack('<8I', f[8:40])
cmdline = f[64:64+512].rstrip(b'\0')
ko = page
ro = ko + ((ks+page-1)//page)*page
open(work+'/kernel.bin','wb').write(f[ko:ko+ks])
open(work+'/ramdisk.gz','wb').write(f[ro:ro+rs])
open(work+'/cmdline.txt','wb').write(cmdline)
EOF

# --- split the concatenated cpio stream into per-segment archives ---
zcat "$WORK/ramdisk.gz" > "$WORK/full.cpio"
python3 - "$WORK" <<'EOF'
import json, os, sys
work = sys.argv[1]
data = open(work+'/full.cpio','rb').read()
pos = 0; bounds = []; members = {}
while pos < len(data):
    while pos < len(data) and data[pos] == 0:
        pos += 1
    if pos >= len(data):
        break
    start = pos
    while True:
        hdr = data[pos:pos+110]
        assert hdr[:6] == b'070701', (pos, hdr[:8])
        namesize = int(hdr[94:102],16); filesize = int(hdr[54:62],16)
        name = data[pos+110:pos+110+namesize-1].decode()
        pos += 110 + namesize; pos = (pos+3)&~3
        if name == 'TRAILER!!!':
            break
        members[name] = filesize   # last-wins
        pos += filesize; pos = (pos+3)&~3
    bounds.append((start, pos))
os.makedirs(work+'/segs', exist_ok=True)
for i,(s,e) in enumerate(bounds):
    open(f'{work}/segs/seg{i+1:03d}.cpio','wb').write(data[s:e])
json.dump(members, open(work+'/members.json','w'))
print(f"segments: {len(bounds)}, unique members: {len(members)}")
EOF

# --- flatten last-wins (kernel initramfs semantics) ---
mkdir -p "$WORK/rd"
for seg in "$WORK"/segs/seg*.cpio; do
	( cd "$WORK/rd" && cpio -idmu --quiet < "$seg" 2>/dev/null )
done

# GATE: every unique member of the stream survives at its last size.
python3 - "$WORK" <<'EOF'
import json, os, sys
work = sys.argv[1]
members = json.load(open(work+'/members.json'))
bad = []
for name, size in members.items():
    p = os.path.join(work, 'rd', name)
    if os.path.islink(p):
        continue
    if not os.path.exists(p):
        bad.append((name, 'missing')); continue
    if os.path.isfile(p) and os.path.getsize(p) != size:
        bad.append((name, f'size {os.path.getsize(p)} != {size}'))
assert not bad, f"FATAL: flatten mismatch: {bad[:10]}"
print(f"GATE OK: all {len(members)} members flattened last-wins")
EOF

# GATE: this is the FINAL production init, not the stale seg-1 one.
for m in 'TB8703N-M190: Android Wi-Fi enablement' 'TB8703N-M220' 'TB8703N-M226' 'M99: close Audio Binder'; do
	grep -q "$m" "$WORK/rd/init" || { echo "FATAL: final init lacks '$m'"; exit 1; }
done
grep -qE 'm24[1-6]-camera' "$WORK/rd/init" && { echo "FATAL: init already has a camera block"; exit 1; }

# --- add the m246 camera payload ---
cp "$here/m246-camera.xml" "$WORK/rd/m246-camera.xml"
cp "$here/m246-camera.rc"  "$WORK/rd/m246-camera.rc"
cp "$STAGE/vendor-bin-hw/android.hardware.camera.provider@2.4-service_64" \
   "$WORK/rd/m246-provider-service"
chmod 755 "$WORK/rd/m246-provider-service"
mkdir -p "$WORK/rd/m246-camera-libs/libcamera/ipa"
cp -a "$STAGE/vendor-lib64/." "$WORK/rd/m246-camera-libs/"
cp "$STAGE/ipa_soft_simple.so" "$WORK/rd/m246-camera-libs/libcamera/ipa/ipa_soft_simple.so"
find "$WORK/rd/m246-camera-libs" -type f -exec chmod 644 {} +
find "$WORK/rd/m246-camera-libs" -type d -exec chmod 755 {} +

# The tracked files are the final versions installed in the ramdisk.
install -m 0755 "$here/init" "$WORK/rd/init"
for src in "$here"/ramdisk/*; do
    name=$(basename "$src")
    [ -f "$WORK/rd/$name" ] || { echo "Unknown ramdisk entry: $name" >&2; exit 1; }
    install -m 0644 "$src" "$WORK/rd/$name"
done

# --- repack as ONE gzip cpio ---
# Reuse the original newc entry order, inode numbers and timestamps.
# A normal cpio run reads those values from the temporary filesystem.
python3 - "$WORK/rd" "$here/ramdisk.list" "$WORK/m246.cpio" <<'PY'
import os, stat, sys
from pathlib import Path

root = Path(sys.argv[1])
entries = [line.split(maxsplit=4) for line in Path(sys.argv[2]).read_text().splitlines()]
files = {str(p.relative_to(root)) for p in root.rglob('*')}
assert files == {e[4] for e in entries} and len(files) == len(entries)

with open(sys.argv[3], 'wb') as out:
    def pad(size):
        out.write(bytes(-out.tell() % size))

    def emit(name, fields, data):
        path = os.fsencode(name) + b'\0'
        out.write(b'070701' + b''.join(b'%08X' % v for v in (*fields, len(path), 0)))
        out.write(path)
        pad(4)
        out.write(data)
        pad(4)

    for ino, mtime, mode, links, name in entries:
        p = root / name
        mode = int(mode, 8)
        assert p.lstat().st_mode == mode, name
        assert stat.S_ISREG(mode) or stat.S_ISDIR(mode), name
        data = p.read_bytes() if stat.S_ISREG(mode) else b''
        emit(name, (int(ino), mode, 0, 0, int(links), int(mtime), len(data), 252, 0, 0, 0), data)
    emit('TRAILER!!!', (0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0), b'')
    pad(512)
PY
gzip -9n < "$WORK/m246.cpio" > "$WORK/ramdisk-m246.gz"

RDS=$(stat -c%s "$WORK/ramdisk-m246.gz")
[ "$RDS" -lt $((32*1024*1024)) ] || { echo "FATAL: ramdisk too big: $RDS"; exit 1; }
echo "ramdisk: $RDS bytes ($(( RDS/1024/1024 )) MiB)"

# --- cmdline: VERBATIM from m240 ---
CMDLINE="$(cat "$WORK/cmdline.txt")"
echo "cmdline: $CMDLINE"

"$MKBOOTIMG" \
    --kernel "$WORK/kernel.bin" \
    --ramdisk "$WORK/ramdisk-m246.gz" \
    --base 0x80000000 --kernel_offset 0x00008000 \
    --ramdisk_offset 0x01000000 --tags_offset 0x00000100 \
    --pagesize 2048 \
    --cmdline "$CMDLINE" \
    -o "$OUT"

# --- final gates ---
python3 - "$BASEIMG" "$OUT" <<'EOF'
import struct, sys, gzip
def parts(img):
    f = open(img,'rb').read()
    ks, ka, rs, ra, ss, sa, tags, page = struct.unpack('<8I', f[8:40])
    ko = page
    ro = ko + ((ks+page-1)//page)*page
    return f[ko:ko+ks], f[ro:ro+rs], f[64:64+512].rstrip(b'\0')
k0, r0, c0 = parts(sys.argv[1])
k1, r1, c1 = parts(sys.argv[2])
assert k0 == k1, "FATAL: kernel bytes differ from m240"
assert c1 == c0, "FATAL: cmdline not verbatim"
rd = gzip.decompress(r1)
for m in [b'TB8703N-M190: Android Wi-Fi enablement', b'TB8703N-M220', b'TB8703N-M226',
          b'M246: 64-bit camera HAL overlay', b'm246-camera-libs/libcamera/ipa/ipa_soft_simple.so',
          b'm246-provider-service', b'm246-camera.xml', b'm246-camera.rc',
          b'm226-sysui-bind.sh', b'm220-vulkan.tb8703n.so', b'm192-bthci']:
    assert m in rd, f"FATAL: marker/payload missing from ramdisk: {m}"
print("GATE OK: kernel + cmdline verbatim; prod overlays + M246 camera payload all present")
EOF
S=$(stat -c%s "$OUT")
[ "$S" -lt $((47*1024*1024)) ] || { echo "FATAL: image too big: $S"; exit 1; }
echo "OK: $OUT ($S bytes)"
