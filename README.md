# fastlio2RV

面向 **进迭时空 SpacemiT K3** 的 ROS 2 激光惯性里程计。项目从 [FASTLIO2_SAM_LC](https://github.com/liangheming/FASTLIO2_SAM_LC) 提取 FAST-LIO2 前端，用 X100 CPU 核与 A100 AI 核协同处理点云和 IMU，输出局部位姿、TF 和去畸变点云。可独立运行，无需 CUDA 或图优化后端。

[快速开始](#快速开始) · [接入雷达](#接入雷达) · [重力对齐](#重力对齐) · [K3 实测](#k3-实测) · [下载录包](https://github.com/GZ89mid/fastlio2RV/releases/tag/k3-rosbags-v1) · [调度与调优](docs/k3-runtime.md) · [FP64 滤波实现](SPINE.md)

在同一块 K3 上连续回放 V65 录包，fastlio2RV 比原前端少用 **45.10% 的 X100 核秒**，**位姿计算 P99 降低 43.50%**。两组都输出 1,143 个有效位姿。接收延迟超过 100 ms 的帧数从 42 降至 0。

![V65 同条件实测。原前端与 fastlio2RV 分别消耗 143.10 和 78.57 X100 核秒。右图逐帧显示点云发出到收到位姿的延迟。](docs/c01-k3.png)

## K3 实测

### 与原版 FAST-LIO2 前端对比

基线取自本项目维护的 FASTLIO2_SAM_LC ROS 2 移植版 `1cafd4b`，保留原 ikd-Tree 和 OpenMP 匹配，关闭 K3 加速。对照为 [fastlio2RV `c67b569`](https://github.com/GZ89mid/fastlio2RV/commit/c67b569cb45d785fb817cf1fe1650aa372d155b9)。两组使用相同的 ROS 2 节点外壳、C01 参数、4 个 X100 和 **65 ms 发布相位**，各原速回放一次 `c01_new`（1,154 帧点云、23,055 条 IMU）。均未运行 SAM 或回环。

| 指标 | SAMLC 原前端 | fastlio2RV |
| --- | ---: | ---: |
| X100 核秒（占 4 核配额） | 143.10（31.01%） | **78.57（17.02%）** |
| A100 核秒（占 8 核配额） | 0（0%） | 176.02（19.07%） |
| 位姿计算均值 / P99 | 34.40 / 63.96 ms | **22.67 / 36.14 ms** |
| 接收延迟中位数 / P99 | 68.66 / 505.92 ms | **67.50 / 69.08 ms** |
| 队列峰值 / 最大排队时间 | 10 帧 / 932.92 ms | **1 帧 / 0.41 ms** |
| 发布间隔超出 95–105 ms | 72 次 | **0 次** |
| 丢帧数 | 0 | 0 |

- **位姿计算**从开始处理该帧算到位姿可用。**接收延迟**从发出点云算到同机订阅端收到位姿，还包含排队、等待发布和 ROS 传输。原前端有一次超过 1 秒的完整回调，后续扫描排队，拉高了 P99。两组接收中位数接近。
- **A100 分担了 X100 的工作**。两类核合计用量从 143.10 增至 254.59 核秒，不能据此推算功耗。收益来自点云并行、树维护和滤波等多处改动。
- **位置差 RMS 为 0.0714 mm**，最大为 0.4252 mm。两组在相同时间戳、同一局部坐标系下直接比较。局部重平衡可能改变等距邻点的选择，轨迹和地图有细微差异。录包缺少外部真值，这两个数只描述版本间差异。

[对照汇总与输出哈希](docs/c01-frontends.csv) · [逐帧延迟与位置差](docs/c01-poses.csv)

### 当前 K3 预设

[启动脚本](tools/k3.sh) 将目标发布相位设为 **55 ms**，减少位姿算好后的等待时间。下表来自重新构建后的整包测试，使用两款雷达各自的默认参数。位姿计算耗时和接收延迟分开统计。

| 录包 | 点云帧 | 位姿 / TF | 发布频率 | 接收 P99 / 最大 | X100 / A100 占用 |
| --- | ---: | ---: | ---: | ---: | ---: |
| SkylandX RoboLiDAR V65（C01） | 1,154 | 1,143 / 1,143 | 9.9992 Hz | 59.82 / 62.09 ms | 16.98% / 19.03% |
| Livox MID-360 | 1,425 | 1,414 / 1,414 | 10.0000 Hz | 60.32 / 63.10 ms | 7.75% / 11.74% |

两包各用 11 帧初始化，随后每帧都有对应位姿，发布间隔均在 95–105 ms 内。每份录包从 65 ms 改到 55 ms 后，轨迹及局部地图的 SHA-256 分别保持一致。占用按里程计进程的核秒除以回放时长及对应的 4 核或 8 核配额计算，播放器单独绑核。详见[六组记录](docs/k3-preset.csv)。

这些结果覆盖同机回放，不含雷达采集、跨机网络或可视化开销。不同场景、传感器配置和并发负载需要重新验证 10 Hz 节拍。

## 快速开始

### 1. 准备环境

已验证 **K3 Com260 IFX · Bianbu 4.0.7 · ROS 2 Humble · GCC 15.2 · SpeRT 0.7.2**。K3 加速路径需要匹配的 TCM 驱动、`spert.hpp` 和 `libspert.so`。脚本从 `/opt/ros/humble/setup.bash` 加载 ROS。没有 SpeRT 时可按[纯 CPU 构建说明](docs/k3-runtime.md#纯-cpu-构建)运行。

先在 K3 上安装 ROS 2 Humble，再用厂商和 ROS 软件源补齐依赖。构建需要 C++17、OpenMP 和 CMake 3.16 或更高版本。实测使用 Eigen 3.4 和 PCL 1.15.1。ROS 依赖见 [package.xml](package.xml)。

```bash
sudo apt update
sudo apt install git build-essential cmake ninja-build patch libeigen3-dev libpcl-dev spacemit-runtime \
  ros-humble-ament-cmake ros-humble-rclcpp ros-humble-rcl-interfaces ros-humble-sensor-msgs ros-humble-nav-msgs \
  ros-humble-geometry-msgs ros-humble-tf2-ros ros-humble-pcl-conversions \
  ros-humble-rclpy ros-humble-tf2-msgs ros-humble-launch-ros python3-psutil curl unzip
```

### 2. 构建并测试

```bash
git clone https://github.com/GZ89mid/fastlio2RV.git
cd fastlio2RV
bash tools/k3.sh build
```

脚本从[随仓库提供的补丁](tools/spine-fp64.patch)提取 RVV 扩展，在 `build-k3/` 编译，执行 CTest，安装到 `install-k3/` 并生成校验文件。无需单独下载 SpineKernel。以下命令都在仓库根目录执行。

### 3. 用公开录包复现

如果已经接好雷达，可以直接[启动实时里程计](#接入雷达)。离线复现时，先停止同一 ROS 域中的其他里程计。以下命令在同一个 Bash 终端中执行，将两份录包下载到独立目录并校验。

```bash
bags=$(mktemp -d "$HOME/fastlio2rv-bags.XXXXXXXX")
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
```

回放脚本自行启动里程计，按传感器时间发送原始消息，结束后自动核验。输出目录必须是新目录。

```bash
id=$(date +%Y%m%d_%H%M%S)
bash tools/k3.sh replay "$bags/c01_new" "results/${id}_v65"
bash tools/k3.sh replay "$bags/mid360_03" "results/${id}_mid"
```

确认命令退出码为 0，末尾显示 `"strict_pass": true`。默认使用 ROS 域 96 和同机 Fast DDS 共享内存，播放器单独绑定到 X100 核 6。脚本检查扫描序号、位姿、TF、地图和 A100 实际执行情况。严格检查要求发布间隔在 95–105 ms 内，发布和接收延迟均不超过 100 ms。短片段可能无法触发 FP64 增益分块，详见[回放与验证](docs/k3-runtime.md#回放与验证)。

| 结果文件 | 用途 |
| --- | --- |
| `slam_odom.csv`、`local.pcd` | 局部轨迹与结束时的活动地图 |
| `metrics.json`、`cadence.json` | 核秒、接收延迟、间隔超限与队列峰值 |
| `run.json`、`mapping.log` | 实际命令、环境变量、各阶段分块与工作核记录 |

## 接入雷达

按设备选择一条启动命令。节点等待外部驱动发布点云和 IMU。启动时保持约 1 秒低运动，确保 IMU 时间覆盖扫描末尾。运行前核对外参、话题和时间单位。

**SkylandX RoboLiDAR V65（默认）**

```bash
bash tools/k3.sh run c01
```

**Livox MID-360（PointCloud2）**

```bash
bash tools/k3.sh run mid360_bag
```

| 预设 | 点云 / IMU 话题 | 逐点绝对时间 / 加速度 | 远场 / 近场体素 |
| --- | --- | --- | --- |
| [V65 精细参数](config/c01.yaml) | `/skylandx/lidar`、`/skylandx/imu` | 秒 / m/s² | 0.05 / 0.20 m |
| [MID-360 通用参数](config/mid360_bag.yaml) | `/livox/lidar`、`/livox/imu` | 纳秒 / g | 0.20 / 0.40 m |

[K3 启动脚本](tools/k3.sh)和 [ROS 2 launch](launch/odometry.launch.py) 都默认选择 `c01`。两种传感器预设都先读取 [mapping.yaml](config/mapping.yaml)，再加载对应 YAML。需要试用 [MID-360 精细参数](docs/k3-runtime.md#传感器参数)时，可以通过命令行单次覆盖。

输入为 `sensor_msgs/msg/PointCloud2` 和 `sensor_msgs/msg/Imu`。点云必须含 FLOAT32 的 `x/y/z/intensity` 与 FLOAT64 的 `timestamp` 或 `time`，时间字段为每点的绝对时间。使用 Livox `CustomMsg` 时请按[单独构建说明](docs/k3-runtime.md#livox-custommsg)配置。

若驱动只提供 best effort，可使用 `bash tools/k3.sh run c01 -p reliable_input:=false`。在同一 ROS 域的另一终端查看首条消息和输出频率。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /slam_odom --once
ros2 topic hz /slam_odom
```

节点发布 `/slam_odom`（`nav_msgs/msg/Odometry`）和 `local → body` 的 TF。有订阅者时还会发布 `/body_cloud` 和 `/local_cloud`。在启动命令末尾追加 `-p save_local_pcd:="$HOME/local_$(date +%s).pcd"`，正常退出时保存局部 XYZI 地图。文件已存在时拒绝覆盖。

## 重力对齐

**V65 和 MID-360 的 ROS 2 预设均默认开启初始横滚角（roll）和俯仰角（pitch）校正。** 启动时让设备保持静止，允许倾斜放置。默认需要至少 1 秒连续低运动数据和 100 个 IMU 样本。通过静止检查后，前端用加速度和角速度各分量的中位数估计重力方向与陀螺仪零偏。

| `lio_builder.align_gravity` | 初始姿态与局部坐标系 |
| --- | --- |
| `true`（ROS 默认） | 将静止加速度计测得的向上方向旋到 `local` 的 +Z，重力沿 −Z。设备若倾斜，`/slam_odom` 和 TF 会反映实际倾角，地图以重力方向为竖直轴。 |
| `false` | 保留初始机体坐标轴，初始旋转为单位阵。仍执行静止初始化和重力补偿，重力向量在该坐标系中可以倾斜。 |

该开关只决定初始化时如何建立局部坐标系。运动中滤波器继续跟踪姿态，爬坡或转弯时不会强制将 roll、pitch 清零。仅凭重力无法确定绝对航向角（yaw）。

### 启动时选择

以下命令任选一条。使用 MID-360 时把 `c01` 换为 `mid360_bag`。

```bash
bash tools/k3.sh run c01 -p lio_builder.align_gravity:=true
bash tools/k3.sh run c01 -p lio_builder.align_gravity:=false
```

使用 ROS 2 launch 时，`align_gravity:=true` 或 `false` 优先于 YAML。省略该参数或传 `config` 则沿用配置文件。普通 launch 的 K3 调度设置见[运行说明](docs/k3-runtime.md)。

```bash
source /opt/ros/humble/setup.bash
source install-k3/share/fastlio2rv/local_setup.bash
ros2 launch fastlio2rv odometry.launch.py profile:=c01 align_gravity:=false
```

启动日志中的 `lio_builder.align_gravity=true/false` 显示生效值，`Gravity initialization accepted` 表示静止初始化通过。可在同一 ROS 域用 `ros2 param get /odometry_node lio_builder.align_gravity` 查询。参数启动后只读，切换时需要重启节点并重新初始化。

- **持久设置**　在 [mapping.yaml](config/mapping.yaml) 中修改 `lio_builder.align_gravity`。V65 的 [c01.yaml](config/c01.yaml) 会覆盖这个值，使用 V65 时请改该文件。MID-360 继承通用值。launch 使用安装目录的 YAML，改动源码配置后需重新安装。
- **录包回放**　例如 `bash tools/k3.sh replay "$bags/c01_new" results/c01_no_align --align-gravity false`。输出目录须为新目录。省略该选项则读取传感器配置。
- **直接调用 C++**　在构造 `fastlio::LIOBuilder` 前设置 `fastlio::LioParams` 的 `params.align_gravity = true;` 或 `false`。直接构造该结构体时默认值为 `false`，ROS 节点会单独读取参数，默认值为 `true`。

**K3 启动实测**　取 V65 和 MID-360 录包各自的前 35 帧，对比默认、显式开启和关闭三种设置。每次均收到 24 个有效位姿及对应 TF。两款雷达的默认轨迹均与显式开启时逐字节一致。以 V65 为例，首个有效位姿的 roll / pitch 在开启时为 −0.561° / −0.335°，关闭时为 −0.002° / +0.001°。差异来自局部坐标系的定义，不能用角度接近零判断定位精度。

[静止检测](include/lio_builder/gravity_initializer.h) · [姿态和重力初始化](src/lio_builder/imu_processor.cpp) · [倾斜与开关测试](tests/input_pipeline_test.cpp)

## K3 上如何分配计算

| 处理环节 | 默认执行方式 |
| --- | --- |
| 输入同步、IMU 积分、体素化和有序写树 | X100 核 0–3，输入就绪后唤醒建图线程 |
| 去畸变、逐点匹配、雅可比、入图分类 | [SpeRT 核池](runtime/)最多使用 8 个 A100，按空闲核和点块数量分配。匹配时最多 3 个 X100 线程协作 |
| 滤波更新 | X100 用 RVV 检查 FP64 雅可比的零列，满足条件时将增益矩阵按列分给 A100。保留完整状态和观测 |
| 局部地图与输出 | 同步局部重平衡，阈值 256。位姿就绪后按相位发布，晚到的真实结果立即发送，不补帧或插值 |

X100 和 A100 共享进程内的点索引与雅可比缓冲区。SpeRT 负责调度，A100 执行 RISC-V 代码。滤波保持 FP64。独立前端适用于需要本地连续位姿的机器人，若需要回环校正或全局地图，可将里程计接入外部后端。

- [运行与调优](docs/k3-runtime.md)涵盖 CPU 构建、原树模式、限核实验、共享内存与故障排查。
- [SpineKernel FP64 扩展](SPINE.md)说明归约条件、矩阵分块及同一程序的开关对照。
- [发布节拍检查](tools/cadence.py)和[结果校验](tools/verify.py)可用于新录包的回归测试，需按实际初始化过程调整验收条件。

## 来源与许可

仓库名为 `fastlio2RV`，ROS 2 包名为 `fastlio2rv`。代码保留 FASTLIO2_SAM_LC 的 [MIT 许可](LICENSE)。IKFoM、ikd-Tree 和外部依赖的来源及使用条件见[第三方声明](THIRD_PARTY_NOTICES.md)。
