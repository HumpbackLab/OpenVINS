# OpenVINS for TideSense

这里维护 TideSense 的 OpenVINS 算法、EuRoC 回放程序和 Nano 板端适配。回放只依赖本仓库源码和通用工具链。相机、ISP 及 IIO 采集由 TideSense 的 `tide_cam` 提供。板端参数与诊断选项见 [Nano 使用说明](nano/README.md)。

| 目标 | 依赖 | 默认产物 |
| --- | --- | --- |
| 主机单元测试 | C++17、Eigen3、OpenCV 4、pkg-config | `build/tests/` |
| ARMv7 回放 | GNU arm-linux-gnueabihf、Eigen3、Boost 1.74.0、Ceres 1.14、OpenCV 4.5.4 | `build/arm/stage/` |
| Nano 实时 VIO 与 IVE | ARMv7 依赖、tide_cam、海思 musl 工具链、Hi3516CV610 SDK 和匹配内核的 MPP 模块 | `build/nano/bundle/`、`build/nano/ive/` |
| ROS 2 发布器 | TideSense 的 ROS 桥接代码、Cyclone DDS 和 ROS 2 ARMv7 运行库 | `build/nano/ros2/` |
| Configurator 安装包 | Nano 实时 VIO、ROS 2 发布器、Tide Configurator 打包脚本 | `build/openvins-nano.tar.gz` |

## 首次构建

在 Ubuntu 22.04 上，从仓库根目录运行以下命令。主机测试覆盖陀螺仪 RANSAC、MSCKF 策略、IVE 金字塔和 IMU 送样。

```bash
sudo apt-get install build-essential git curl ca-certificates bzip2 cmake pkg-config \
    libeigen3-dev libopencv-dev gcc-arm-linux-gnueabihf g++-arm-linux-gnueabihf qemu-user
tools/test-host.sh
tools/build-deps.sh
tools/build-arm.sh build/arm -DCMAKE_CROSSCOMPILING_EMULATOR=qemu-arm
ctest --test-dir build/arm --output-on-failure
```

[依赖脚本](tools/build-deps.sh) 校验 Boost 源码包 SHA-256，并按提交号取 Ceres 与 OpenCV，使用 OpenCV 自带的 zlib。默认下载和编译缓存位于 `deps/src`，安装到 `deps/armhf`。可设置 `DEPS_WORK`、`ARMHF_PREFIX` 和 `JOBS`，复用兼容的静态依赖时将同一 `ARMHF_PREFIX` 传给后续构建。改变工具链或依赖版本时使用新目录。

在 ARMv7 Linux 上用 `stage/bin/openvins_replay_benchmark` 回放。移动到其他设备时显式传入配置路径。精简 OpenCV 适合 PGM 灰度序列，原始 EuRoC PNG 需先转换。示例从 `stage` 目录执行。

```bash
bin/openvins_replay_benchmark --dataset /data/V1_01 --config-dir share/openvins/euroc_mav \
    --profile mono --native-init --samples 20 --warmup 5 --max-slam 0 --trajectory poses.csv
```

## 编译 Nano 实时程序

准备 TideSense 中含 `tide_cam/src/cv610/camera_isp.c` 和 `tide_cam/recording/cv610/live-imu.h` 的版本（迁移提交 `dff34dc225bf`），在 SDK 工作区先构建 Nano 内核及 MPP 模块。以下按 SDK 工作区在 `~/cv610`、TideSense 在 `~/sophpi` 举例。

```bash
source "$HOME/cv610/cv610-env.sh"
export CV610_SDK_DIR="$HOME/cv610/Hi3516CV610"
export TIDESENSE_ROOT="$HOME/sophpi"
export TIDE_CAM_DIR="$TIDESENSE_ROOT/tide_cam"
nano/build.sh
```

`nano/build.sh [输出目录]` 会自行编译回放和实时估计器。估计器用 glibc 静态链接。相机进程及 IVE 辅助进程用海思 musl，分别取用 SDK 的 `soc/include`、`soc/config/gcc`、`soc/libs/musl`、`soc/drivers/mpp/cbb/isp`（tide_cam 的 I²C 适配）、`examples/mpp/common/sdk_init` 和 `output/mpp/ko`。请确保工具链的 `arm-v01c02-linux-musleabi-gcc` 在 PATH 内。部署实时 VIO 需要 bundle 内的 live 目录。离线 IVE 回放还需复制同级的 ive 目录。

- 默认产物支持 FP32 和混合精度。FP64 对照用 `OPENVINS_PRECISION=fp64 nano/build.sh build/fp64`，运行时设置 `OPENVINS_BACKEND=fp64`。
- 可选 NPU 回放用 `OPENVINS_NPU=ON nano/build.sh build/npu`，另生成 npu 目录。
- 若已有依赖前缀缺少 zlib 头文件，用 `OPENVINS_ZLIB_INCLUDE` 指向含匹配的 zlib.h 和 zconf.h 的目录。

## ROS 2 和安装包

ROS 2 仅在发布位姿或打 Configurator 包时需要。TideSense 的 `scripts/schurvins/native_dds/build.sh` 按 `sources.repos` 准备 `install/native-dds/venv` 和 `install/native-dds/ws/src`。本仓库用这些源文件交叉编译 ARMv7 运行库和 `scripts/schurvins/ros_bridge_native.cpp`。已有 ARMv7 运行库时可设置 `OPENVINS_ROS2_ARMV7_PREFIX` 跳过 colcon 构建。

```bash
nano/build-ros2.sh "$TIDESENSE_ROOT"
bash "$TIDESENSE_ROOT/tide_configurator/boards/tidesense_nano/package-openvins.sh" \
    "$PWD/build/nano/bundle" "$PWD/build/nano/ros2" - "$PWD/build/openvins-nano.tar.gz"
```

`-` 生成无设备标定的包。通过 Configurator 部署到 `/mnt/sdcard/openvins` 后，先应用本机的单目相机与 IMU 联合标定。仓库中的 EuRoC 配置只用于回放。

## 同步上游与审查改动

`main` 基于 [rpng/open_vins](https://github.com/rpng/open_vins) 的
[`69488123`](https://github.com/rpng/open_vins/commit/69488123ed9362dd44b6f28e7f4680abbff1442b)。
`upstream/master` 保存对应的官方基线。使用以下命令检查本仓库的提交和算法差异。

```bash
git log --oneline origin/upstream/master..main
git diff origin/upstream/master...main -- ov_core/src ov_msckf/src
```

原有 ROS 和无 ROS 构建仍使用各自的 CMake 工程。TideSense 的交叉编译入口位于
`benchmarks/openvins_replay`，在此目标开启 `OPENVINS_TIDESENSE`。
前端直接修改 `ov_core/src/track`，包含陀螺仪预测、IVE LK、RANSAC 和特征补充。
后端直接修改 `ov_msckf/src`。两种精度共享同一套传播和更新实现，
`state/FilterTypes.h` 选择矩阵精度。时间戳、名义状态、相机模型和初始化维持双精度。
相机与 IVE 服务进程及其通信协议在 `nano/`。切换自旧版时请使用新的构建目录。

此前 Nano 算法以官方 v2.7 的 `93adc241` 为基线，来自 `fpga_openvins` 的
`0d7052e6d20d`、TideSense 的 `20a9e9c9175f` 和 Hi3516CV610 的 `58f62af4efd0`。
依赖脚本源自 `fpga_vio` 的 `8fecb19d88e5`。离线回放无需检出这些项目。
上游版权和 [GPL 许可证](LICENSE) 随源码保留。
