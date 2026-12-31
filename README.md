# fastlio2RV · pure-cpu

[![CPU builds](https://github.com/GZ89mid/fastlio2RV/actions/workflows/cpu.yml/badge.svg?branch=pure-cpu)](https://github.com/GZ89mid/fastlio2RV/actions/workflows/cpu.yml?query=branch%3Apure-cpu)

**面向 Linux x86-64、ARM64 和 RISC-V 的 ROS 2 激光惯性里程计。** 从 [FASTLIO2_SAM_LC](https://github.com/liangheming/FASTLIO2_SAM_LC) 提取 FAST-LIO2 前端，接收点云和 IMU，发布局部位姿、TF 和去畸变点云。保留 FP64 滤波、ikd-Tree、静止检测、零速更新和启动时的重力对齐。无回环和全局图优化。

本分支用 C++17、Eigen、PCL 和 OpenMP 完成计算。构建与运行均无需 A100、SpeRT、SpineKernel、RVV 头文件或专用指令。请在各目标架构分别编译。通用构建沿用工具链的目标指令集，编译器和 Eigen 可以使用本机支持的 SIMD。目标机器还须支持所用系统库的指令集。K3 的 CPU 与 A100 协同版本见 [main](https://github.com/GZ89mid/fastlio2RV/tree/main)。

## 快速开始

先配置 Linux 上的 ROS 2 Humble 软件源。下列依赖适用于 Ubuntu 22.04 的 GCC 构建，K3 使用板载系统的 ROS 2 软件源。

```bash
sudo apt update
sudo apt install git build-essential cmake ninja-build libeigen3-dev libpcl-dev \
  ros-humble-ament-cmake ros-humble-rclcpp ros-humble-rcl-interfaces \
  ros-humble-sensor-msgs ros-humble-nav-msgs ros-humble-geometry-msgs \
  ros-humble-tf2-ros ros-humble-pcl-conversions ros-humble-launch-ros \
  ros-humble-rclpy ros-humble-tf2-msgs python3-psutil util-linux curl unzip

git clone --branch pure-cpu --single-branch https://github.com/GZ89mid/fastlio2RV.git fastlio2RV-cpu
cd fastlio2RV-cpu
source /opt/ros/humble/setup.bash
JOBS=2 bash tools/cpu.sh build
```

通用入口在 `build/` 编译，执行输入、树、零速更新和重力初始化测试，再安装到 `install/` 并检查动态链接。内存紧张时可设 `JOBS=1`。构建并行度和运行时的 OpenMP 线程数相互独立。

## 连接雷达

以下两个预设任选一个。启动后保持静止至少 1 秒，确认 IMU 消息覆盖每帧点云的结束时刻。使用自己的雷达时请先核对外参、时间单位和 QoS。

```bash
OMP_NUM_THREADS=4 bash tools/cpu.sh run c01
# 或
OMP_NUM_THREADS=4 bash tools/cpu.sh run mid360_bag
```

| 预设 | 点云和 IMU 话题 | 逐点绝对时间 / 加速度 | 远场 / 近场体素 |
| --- | --- | --- | --- |
| [SkylandX V65 精细参数](config/c01.yaml) | `/skylandx/lidar`、`/skylandx/imu` | 秒 / m/s² | 0.05 / 0.20 m |
| [Livox MID-360 录包参数](config/mid360_bag.yaml) | `/livox/lidar`、`/livox/imu` | 纳秒 / g | 0.20 / 0.40 m |

- 两种预设均先加载 [mapping.yaml](config/mapping.yaml)。输入为 `sensor_msgs/msg/PointCloud2` 和 `sensor_msgs/msg/Imu`。点云应含 FLOAT32 的 `x/y/z/intensity` 与 FLOAT64 的 `timestamp` 或 `time`。驱动只发 best effort 时，在启动命令后追加 `-p reliable_input:=false`。
- 默认发布 `/slam_odom` 和 `local → body` 的 TF。订阅 `/body_cloud`、`/local_cloud` 可查看点云。追加 `-p save_local_pcd:="$HOME/local_$(date +%s).pcd"`，正常退出时保存活动地图。
- 如需 Livox `CustomMsg`，先加载已安装的 `livox_ros_driver2` 环境，执行 `FASTLIO_WITH_LIVOX=ON bash tools/cpu.sh build`，然后通过下方 launch 入口选择 `profile:=default` 并按实际传感器提供 `params_file`。

### 初始重力对齐

两个预设均默认估计重力和陀螺仪零偏，并用重力方向校正初始 roll、pitch。关闭 `lio_builder.align_gravity` 可保留初始机体坐标轴，重力估计和补偿仍然生效。该选项仅在启动时生效，无法确定绝对 yaw。

```bash
bash tools/cpu.sh run c01 -p lio_builder.align_gravity:=false
# 也可以用标准 ROS 2 launch，省略 align_gravity 即沿用 YAML
source install/share/fastlio2rv/local_setup.bash
ros2 launch fastlio2rv odometry.launch.py profile:=c01 align_gravity:=false
```

## 回放与验证

使用[公开测试录包](https://github.com/GZ89mid/fastlio2RV/releases/tag/k3-rosbags-v1)或相同话题和字段的单文件 SQLite3 ROS 2 录包。脚本自行启动里程计，按扫描时间戳 1× 回放。请使用空闲 ROS 域和新的结果目录。

```bash
bags=$(mktemp -d)
release=https://github.com/GZ89mid/fastlio2RV/releases/download/k3-rosbags-v1
(
  set -e
  cd "$bags"
  for file in c01_new.zip mid360_03.zip SHA256SUMS.txt; do
    curl -fL --retry 3 "$release/$file" -o "$file"
  done
  sha256sum -c SHA256SUMS.txt
  unzip -q c01_new.zip
  unzip -q mid360_03.zip
)
bash tools/cpu.sh replay "$bags/c01_new" results/v65
bash tools/cpu.sh replay "$bags/mid360_03" results/mid
```

回放器从进程可用的 CPU 中选择至多 4 个，可追加 `--x 2` 指定核数。用 `--no-map` 跳过保存地图，`--align-gravity false` 关闭初始对齐。回放校验针对上述录包的 10 Hz 扫描时长和 11 帧初始化窗口，其他传感器请用实时入口及对应参数。

| 输出 | 含义 |
| --- | --- |
| `slam_odom.csv`、`tf.csv`、`local.pcd` | 轨迹、TF、结束时的局部地图 |
| `metrics.json`、`cadence.json` | CPU 核秒、平均核数、内存采样、延迟分位数和发布间隔 |
| `run.json`、`mapping.log`、`threads.csv`、`loaded.txt` | 命令与参数、逐帧阶段计时、线程亲和性、进程加载的可执行文件与库 |

`tools/verify.py` 校验输入完整性、位姿和 TF 一致性、线程与依赖。传入同一录包的多个结果目录时还会比较轨迹与地图的 SHA-256。浮点结果可能随工具链或架构变化。

### 无需下载录包的自测

```bash
python3 -B tools/synthetic_bag.py make /tmp/rv-synthetic --frames 120 --distance 3
bash tools/cpu.sh replay /tmp/rv-synthetic /tmp/rv-result --no-map
python3 -B tools/synthetic_bag.py check /tmp/rv-synthetic/truth.csv /tmp/rv-result/slam_odom.csv
```

[跨架构 CI](.github/workflows/cpu.yml) 在 x86-64 和 ARM64 的 ROS 2 Humble 容器中使用这条仿真路线，检查 109 个有效位姿、位置 ATE RMSE 小于 5 cm、1 秒 RPE RMSE 小于 2 cm。阈值只用于回归检查。

## K3 的纯 CPU 预设

```bash
bash tools/k3.sh build
K3_X100_CORES=4 bash tools/k3.sh replay "$bags/c01_new" results/k3-v65-4
K3_X100_CORES=8 bash tools/k3.sh replay "$bags/c01_new" results/k3-v65-8
K3_X100_CORES=4 bash tools/k3.sh replay "$bags/mid360_03" results/k3-mid-4
# 实时使用
bash tools/k3.sh run c01
```

`tools/k3.sh` 使用独立的 `build-cpu/` 和 `install-cpu/`。里程计使用从 0 开始的 1–8 个 X100 核，回放器绑定 CPU 6。仅该预设在 RISC-V GCC 上对 `lio_builder.cpp` 关闭自动向量化，避免 K3 工具链生成的滤波代码拖慢回放。其余编译单元沿用工具链默认设置。源码中的 `K3_RT_*` 等历史名称控制 CPU 处理路径和计时。

K3 预设使用 75 ms 目标发布相位，可用 `K3_POSE_DELAY_MS` 在 1–99 ms 内调整。通用入口默认在位姿就绪后立即发布。K3 入口额外执行 `tools/cadence.py --strict`，要求每个发布间隔在 95–105 ms 内，发布和接收延迟均不超过 100 ms。超限返回非零，详情保存在 `cadence.json`。

### K3 实测

在 K3 上使用 GCC 15.2、ROS 2 Humble、4 个 X100 和上面的默认 K3 预设，1× 回放 V65 的 `c01_new` 一次。1,154 帧点云和 23,055 条 IMU 全部收齐，前 11 帧用于初始化，得到 **1,143 个位姿和 1,143 个 TF**。

| 指标 | 四核纯 CPU |
| --- | ---: |
| 发布频率 / 超出 95–105 ms 的发布间隔 | 9.999 Hz / 0 次 |
| 计算至位姿就绪，均值 / P99 | 35.01 / 66.76 ms |
| 接收延迟，中位数 / P99 / 最大 | 78.55 / 80.50 / 85.36 ms |
| 里程计 CPU 核秒 / 平均核数 | 147.14 / 1.28 |
| 进程 RSS 采样峰值 | 302.72 MiB |

接收延迟从回放器提交点云算到同机收到对应里程计，含目标发布相位和 ROS 通信。回放器提前发送覆盖扫描末尾的 IMU，CPU 统计只计里程计进程。与同一录包已有的四核 X100 加八核 A100 轨迹按相同时间戳直接比较，位置差 RMS 为 0.075 mm，最大为 0.534 mm。录包没有外部真值，这组差异只能用于检查版本一致性。

调优前在同一块 K3 上用默认 GCC 代码生成和 55 ms 发布相位回放，四核有 6 帧未同步。建议在 K3 上使用 `tools/k3.sh`。其他机器的处理速度、发布抖动和实时性需在对应硬件上测量。

## 来源与许可

见 [LICENSE](LICENSE) 和 [第三方声明](THIRD_PARTY_NOTICES.md)。IKFoM 与 ikd-Tree 等组件保留各自的声明和适用条款。
