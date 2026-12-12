# Lenovo TB-8703N · M246

The August 21, 2026 boot image uses the M240 Linux 6.12.0+ kernel,
the MSM8953 board DTB and the full Android 16 ramdisk with the 64-bit
camera provider. The original device-tested image is
`../tb8703n-m246-camera64c-boot.img`. Its ramdisk retains the same
authorized ADB public key as M237. Keep these development images private.

## Rebuild on the original host

The top-level Makefile now builds M248. To reproduce the M246 kernel,
use the source tree and rebuild instructions at tag `tb8703n-m246`.
With an existing verified M246 kernel output, the scripts in this directory
can still reconstruct the original image from the current checkout.

```bash
recipe="$PWD/m0-initramfs/m246"
work=$(mktemp -d)
"$recipe/build_m240.sh" "$KERNEL_OUTPUT" "$work/tb8703n-m240-dmaheaps-boot.img"
"$recipe/build_m246.sh" "$work/tb8703n-m240-dmaheaps-boot.img" "$work/tb8703n-m246-camera64c-boot.img"
(cd "$work" && sha256sum -c --ignore-missing "$recipe/boot.sha256")
```

The M237 ramdisk source comes from the `tb8703n-m246` Git tag. In a checkout
without that tag, supply the original image via `M237_IMAGE` instead.
Its SHA-256 is verified before unpacking.

The kernel recipe uses the exact embedded configuration saved as
`../tb8703n.config`. The original firmware output directory is gone.
The two identical A530 blobs come from the Lenovo vendor tree. The make
override retains the original path in the embedded configuration.
Python runs without site packages so Kconfig sees the original set of
options. The build number, timestamps and compiler identity reproduce
the historical build. `kernel.sha256` checks the config, symbol map,
Image, Image.gz and DTB.

M240 reuses the M237 ramdisk and command line. M246 flattens all 28
ramdisk segments in sequence and adds the camera overlay.
The tracked init and the files in `ramdisk/` replace their base versions. `ramdisk.list` stores
inode, mtime, octal mode, link count and path in the original newc order.
These values reproduce the original archive independently of temporary
directory timestamps.

## Inputs outside the kernel repository

Paths below are relative to `$WORKSPACE`. The build also
uses Bash, Python 3, GNU make, cpio, gzip and the kernel host build tools.

| Input | Default path or version | Override |
| --- | --- | --- |
| GCC 16.1.0, binutils 2.46 | `TB8703/toolchain/gcc-16.1.0-nolibc/aarch64-linux/bin/aarch64-linux-` | `CROSS_COMPILE` |
| A530 firmware | `los23/vendor/lenovo/msm8953-common/proprietary/vendor/firmware` | `FIRMWARE_DIR` |
| LineageOS tree | `los23` | `LOS` |
| Android image packer | `los23/system/tools/mkbootimg/mkbootimg.py` | `MKBOOTIMG` |
| Camera provider and libraries | `los23/autodev_runs/run-20260820-camera-hal3-gcam/c3-stage` | `STAGE` |

Use absolute paths for overrides. The camera stage is a prebuilt input.
Check its files with `sha256sum -c /absolute/path/to/c3-stage.sha256`
from the staging directory. The archived Meson options and NDK r27c
cross file describe the libcamera build.

`projects.json` pins the related Git repositories on this host. The
LineageOS projects with local changes have a `tb8703n-m246` branch.
Existing project checkouts and indexes were left in place. The list
also records libcamera, lk2nd, the board repositories and mkbootimg.
Use the original LineageOS manifest for the rest of the Android tree.
