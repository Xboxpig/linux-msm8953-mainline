# TB8703N M248

系统使用主线内核、设备树和 Android HAL3 的传感器元数据确定画面方向。
Linux 按逆时针报告安装角，HAL3 按顺时针报告 Android 角度。

| 传感器 | V4L2 安装角 | Android SENSOR_ORIENTATION |
| --- | ---: | ---: |
| 后摄 IMX219 | 270° | 90° |
| 前摄 OV02A10 | 90° | 270° |

CAMSS 在本机型设置最小 REQBUFS 分配数为 8。libcamera 软件 ISP 仍申请并排队 8 个采集缓冲区。
内核分配下限与实际排队数各自独立。原始帧进入软件 ISP 后，VFE 仍有可用缓冲区。

保留后摄 DW9718S 自动对焦、自动曝光和传感器增益换算。自动白平衡与图像调整使用原算法默认值。
内核继续使用 continuous-wdt-shell，保持硬件看门狗喂狗。

## 重建

Linux 和 libcamera 仓库使用长期维护分支 `tb8703n/6.12-mainline`。
两个仓库均有 `tb8703n-m246`、`tb8703n-m247` 和 `tb8703n-m248` 标签。
`libcamera.rev` 指定本版本对应的 libcamera 提交。

在内核仓库根目录使用以下目标。默认重新编译内核和设备树，使用当前版本固定的相机库及马达模块。
`verify` 校验 M248 的构建产物及整个镜像的 SHA-256。
`boot` 将通过预检的镜像写入新文件。可通过 `KERNEL_OUTPUT` 指定已编译的内核输出目录。

```bash
make -C m0-initramfs verify
make -C m0-initramfs boot OUTPUT=/absolute/path/to/new-boot.img
```

### 使用归档产物打包

在原构建主机的内核仓库根目录执行下列命令。需要 M246 基线镜像或带本机授权的 M246 镜像。
生成的镜像沿用输入镜像的 ADB 公钥，仅供本机开发使用。

```bash
recipe="$PWD/m0-initramfs/m248"
out=$(mktemp -d)
base="$recipe/../tb8703n-m246-camera64c-boot.img"
(cd "$recipe/artifacts" && sha256sum -c ../artifacts.sha256)
python3 "$recipe/pack_m248.py" "$base" "$recipe/artifacts" "$out/m248.img"
python3 "$recipe/preflight_continuous.py" ../../los23/autodev_stack/eval/preflight_boot_gates.py "$out/m248.img"
```

如需从源代码重编内核，运行 `"$recipe/build-kernel.sh" "$out/kernel"`。
将输出目录 arch/arm64/boot 下的 Image.gz 和 dts/qcom/msm8953-lenovo-tb8703n.dtb
与三个相机库、已核对符号版本的 tb8703n_vcm.ko 一起放入打包输入目录。
artifacts.sha256 对应此版本的实测二进制文件。

## 相机库与对焦模块

在 TB8703/libcamera-work/libcamera 下使用本目录 libcamera.rev 固定的提交。
在已有 Android 交叉编译目录中重新构建时设置 OUT 为新的绝对路径。
NDK 位于 TB8703/libcamera-work/android-ndk-r27c。

```bash
mkdir -p "$OUT"
ndk=../android-ndk-r27c/toolchains/llvm/prebuilt/linux-x86_64/bin
ninja -C build-android -j1 src/android/libcamera-hal.so src/ipa/simple/ipa_soft_simple.so src/libcamera/libcamera.so
"$ndk/llvm-strip" -o "$OUT/camera.qcom.so" build-android/src/android/libcamera-hal.so
"$ndk/llvm-strip" -o "$OUT/ipa_soft_simple.so" build-android/src/ipa/simple/ipa_soft_simple.so
"$ndk/llvm-strip" -o "$OUT/libcamera.so" build-android/src/libcamera/libcamera.so
```

将 lens 复制到 TB8703 下的独立构建目录。用本目录的 build-kernel.sh 在该构建目录下生成 linux-build，再执行 lens/compile.sh。模块会核对内核符号版本。

## 验证

使用 NDK 的 aarch64-linux-android35-clang -O2 check_camera.c -o check_camera。
关闭客户端后在平板以 root 执行。测试只查询控制项、申请和释放 DMA-BUF 槽位，不开启图像流。
检查 V4L2 方向和两个 VFE 共 6 个视频节点的缓冲区下限。
另用 tests/timing.cpp 测量 Camera2 帧间隔，只输出统计信息。
tests/timing.cpp 用同一 NDK 的 aarch64-linux-android35-clang++ 编译，参数为
-std=c++17 -O2 -static-libstdc++ -lcamera2ndk -ldl -lmediandk -landroid。
