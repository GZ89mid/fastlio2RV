# fastlio2RV

[K3 一键构建与启动](tools/k3.sh) · [SpineKernel FP64 滤波原理](SPINE.md) · [下载两份 ROS 2 录包](https://github.com/GZ89mid/fastlio2RV/releases/tag/k3-rosbags-v1)

仓库名为 `fastlio2RV`，ROS 2 包名为 `fastlio2rv`。从旧版升级时请使用新的构建目录和安装前缀。跨进程 A100 资源锁沿用原有协议名，以兼容已有的 K3 程序。

从本工作区的 FASTLIO2_SAM_LC 提取的 ROS 2 激光惯性里程计。目标板为进迭时空 K3。发布 `local → body` 的局部位姿，接收点云和 IMU。独立编译与回放不需要 SAM、GTSAM、VGICP、GLIM 或 CUDA。保存的是活动局部地图，未做回环校正。

## K3 推荐配置 · 连续 10 Hz

以稳定输出、保留观测和释放 X100 时间为目标，优先使用 [tools/k3.sh](tools/k3.sh)。已对照的输入为 SkylandX RoboLiDAR V65（C01）和 Livox MID-360 的 PointCloud2 录包。普通 ROS 启动与无 SpeRT 构建仍可独立使用。

在 K3 安装下节的依赖及 GNU patch。在仓库根目录执行以下命令。首次构建会从仓库自带补丁提取 FP64 RVV 扩展，使用独立的 `build-k3/` 和 `install-k3/`，无需下载 SpineKernel 或改动系统库。

```bash
bash tools/k3.sh build
bash tools/k3.sh run c01
```

第二条命令等待外部 ROS 数据。MID-360 录包对应的 PointCloud2 发布者可用 `bash tools/k3.sh run mid360_bag`。C01 使用秒和 m/s²，MID-360 录包使用纳秒和 g。两种 YAML 默认使用可靠传输。如果雷达驱动只提供 best effort，在末尾追加 `-p reliable_input:=false`。接入实际设备时核对外参、话题、时间单位和 QoS。实时启动继承当前 ROS 域和网络配置。

| 预设项 | 取值和作用 |
|---|---|
| X100 | 节点绑定 0–3 核，OpenMP 4 线程、被动等待，OpenBLAS 单线程，混合匹配最多 3 个主机工人 |
| A100 | 进程及前端上限均为 8，按空闲核与分块数分配。启用 `match,deskew,jacobian,classify,gain`，专用模式不做空闲回收 |
| 计算 | 近远点沿用原生表达式，启用共享点索引和雅可比。FP64 `pool` 仅对满足条件的增益矩阵分块。体素化与有序写树保留在 X100 |
| 节拍 | 事件驱动输入，启用同帧匹配复用与位姿提前提交，目标发布相位 55 ms。同步检查参数 `local_rate=100.0`，每个有效扫描只输出一次 |
| 地图 | 同步局部重平衡，`K3_RT_TREE=1`、`K3_TREE_LIMIT=256`。对照原树时等距点顺序可能改变，要求原树布局时使用下节的 `exact` 配置 |

### 独立重放

先停止外部里程计。将[两份实测录包](https://github.com/GZ89mid/fastlio2RV/releases/tag/k3-rosbags-v1)解压，令 `bags` 指向同时包含 `c01_new/` 与 `mid360_03/` 的目录。回放命令自行启动并退出里程计。每次运行使用新的输出目录。

```bash
bags="$HOME/k3_slam/ws/src/fastlio/rosbag"
id=$(date +%Y%m%d_%H%M%S)
bash tools/k3.sh replay "$bags/c01_new" "results/${id}_c01"
bash tools/k3.sh replay "$bags/mid360_03" "results/${id}_mid"
```

仅回放模式默认使用域 96、同机 Fast DDS 共享内存与独立的核 6 播放器。它按传感器时间连续发送，检查输入、轨迹、TF、地图、实际 A100 工作线程、FP64 增益派发和严格节拍，失败时保留输出。此验收面向上述完整录包。短片段可能没有足够大的增益矩阵，通用测试可用 `tools/replay.py`。

可在任一启动或回放命令前加 `K3_POSE_DELAY_MS=65` 复查较大的调度余量。更改相位调整的是位姿等待时间，不改变滤波计算。点云分流直接使用原生表达式，避免为单独调用 FP32 归约而打包与回读。参见[双雷达三路对照](https://github.com/spacemit-com/spacemit-open-contributions/pull/5)。

以下命令以 C01 为例，在本地复核两种相位的完整轨迹及地图。使用上一步生成的 55 ms 结果，确保两次传入同一路径的录包。

```bash
K3_POSE_DELAY_MS=65 bash tools/k3.sh replay "$bags/c01_new" "results/${id}_c01_65"
python3 -B tools/verify.py "results/${id}_c01" "results/${id}_c01_65"
```

### 双雷达整包验证

同一台 K3 上，先在同一可执行文件中把发布相位从 65 ms 调到 55 ms，再用上面的脚本从干净源码离线构建，按相反顺序复测。三列 P99 均为点云送出至同机订阅端收到位姿的时间，单位 ms。每列每个录包各跑一次。

| 录包 | 有效位姿 / TF | 原 65 ms | 只改相位 55 ms | 新构建 55 ms | 新构建最大延迟 | X100 核秒 | A100 核秒 |
|---|---:|---:|---:|---:|---:|---:|---:|
| V65 | 1143 / 1143 | 69.08 | 59.74 | 59.82 | 62.09 | 78.37 | 175.67 |
| MID-360 | 1414 / 1414 | 69.68 | 59.82 | 60.32 | 63.10 | 44.19 | 133.76 |

V65 输入 1,154 帧，MID-360 输入 1,425 帧。各用 11 帧初始化。所有工况均保持约 10 Hz，发布间隔在 95–105 ms 内，无丢帧或队列溢出。每份录包的三组轨迹与局部地图 SHA-256 各自相同。核秒来自新构建整包的进程与线程 CPU 计时，播放器另计。见[逐组统计、接收抖动及输出指纹](docs/k3-preset.csv)。

55 ms 配置减少的是等待时间，X100 核秒与 65 ms 接近。两条实录没有外部定位真值。上述结果仅覆盖同机回放与相同局部树策略，未计入实车采集或跨机网络时延。

## 常规构建与原树运行

已测试 Bianbu 4.0.7、ROS 2 Humble、GCC 15.2、CMake、Ninja、PCL 1.15.1、Eigen 3.4、OpenMP、SpeRT 0.7.2 及 K3 驱动。安装 `rclcpp`、`sensor_msgs`、`nav_msgs`、`geometry_msgs`、`tf2_ros` 和 `pcl_conversions`。测试脚本还需 Python 3、psutil、rclpy 和 tf2_msgs。所有命令在项目根目录执行。

```bash
source /opt/ros/humble/setup.bash
export FASTLIO_WITH_LIVOX=OFF
bash tools/build.sh
source install/share/fastlio2rv/local_setup.bash
K3_A100_CORES=8 K3_A100_STAGES=match,deskew,jacobian,classify \
  K3_RT_INPUT=1 K3_RT_MATCH=1 K3_RT_TREE=exact K3_RT_POSE=1 \
  K3_MATCH_HYBRID=1 K3_MATCH_HOSTS=3 OMP_NUM_THREADS=4 OMP_WAIT_POLICY=PASSIVE \
  taskset -c 0-3 ros2 launch fastlio2rv odometry.launch.py profile:=c01 local_rate:=100.0
```

上述启动命令等待外部输入。普通 ROS 工作区也可用 `colcon build --packages-select fastlio2rv` 构建。完全关闭 SpeRT 时使用 `FASTLIO_K3_FRONT=OFF BUILD_DIR="$PWD/build-cpu" INSTALL_DIR="$PWD/install-cpu" bash tools/build.sh`。工具脚本在 K3 上以 RV64GC 编译前端并关闭自动向量化。外部库可能采用各自的优化。

| 配置 | 输入或输出 |
| --- | --- |
| `profile:=c01` | `/skylandx/lidar` 与 `/skylandx/imu`，逐点绝对秒，单位 m/s² |
| `profile:=mid360_bag` | `/livox/lidar` 与 `/livox/imu`，逐点绝对纳秒，单位 g |
| `profile:=default` | `mapping.yaml`，默认是 Livox CustomMsg，需要在 CMake 启用 `FASTLIO_WITH_LIVOX` 并安装驱动 |
| `/slam_odom` | nav_msgs/Odometry，配套 TF 为 local 到 body |
| `/body_cloud`、`/local_cloud` | 有订阅时发布，独立测量时不附带可视化负载 |
| `save_local_pcd:=/绝对路径/新文件.pcd` | 节点正常退出时保存局部 XYZI 地图。要求同步重建。拒绝覆盖已有文件 |

## 调用 A100

`runtime` 是可独立编译安装的共享库。启用后，前端、融合项目的 VGICP 和 SAM 可以共用同一进程的 SpeRT 工作核。按需获得单核流，按当前空闲数量决定每次可并行的宽度。外层工作在 A100 运行时，嵌套任务以当前核为协调核，借用其余空闲核，不等待被上层占用的核。每个并行工作先领取独立索引，剩余工作动态发放。调用者等待所有分块完成。仅在没有执行任何分块时允许主机回退，部分执行后遇错会向上抛出。

| 环境变量 | 用法 |
| --- | --- |
| `K3_A100_CORES` | 全进程硬上限 0 至 8，0 关闭，auto 最多八核。仅设置这个变量就可启用前端。两种核数变量均未设置时前端保留 CPU 路径 |
| `K3_FRONT_CORES` | 前端上限 0 至 8 或 auto，服从进程上限。auto 根据匹配时间滑动估计调节工作核数。sweep 仅用于按调用轮换宽度的诊断 |
| `K3_MATCH_TARGET_US` | auto 匹配的软目标，默认 14000 微秒。不会截断迭代、取消匹配或丢弃输入 |
| `K3_A100_STAGES` | 默认 match。逗号分隔，无空格，可用 match、jacobian、deskew、voxel、insert、rebuild、classify、gain 或 all。gain 需要构建 FP64 扩展并启用 pool |
| `K3_A100_IDLE_MS` | 默认 0，持有已获授权直至进程退出。正数启用空闲回收，扫描周期约为阈值的一半。多进程共用时可从 400 开始实测 |
| `K3_TRACE=1` | 记录输入队列与逐帧各阶段的单调时钟时间。退出时的 K3_POOL 报告 1 至 8 核调用次数，K3_WORK 报告实际核、任务 ID 和处理块数 |

传感器时间、原有点云类型、迭代判据、有效点收集顺序和滤波公式保持不变。IMU 积分在 X100 上执行。去畸变按 IMU 时间段、近邻查询和雅可比按点并行。PCL 体素化和地图写入保持串行顺序，可交给任意一个空闲 A100。地图点分类、超过阈值的独立左右子树可进一步并行。使用同步重建，原始异步重建路径不并行迁移查询或树操作。A100 执行 RISC-V 代码，前端没有引入 IME 半精度近似。

多进程采用 Linux 抽象 Unix 域套接字作非阻塞容量计数，退出时自动释放。只对同一网络命名空间中使用本版库的进程有效。SpeRT 决定物理核。无关程序使用独立运行库时仍可能发生仲裁等待，无法保证硬实时。使用 `bash tools/contention.sh /tmp/新的测试目录` 比较持有授权和空闲回收。嵌套阶段的任务耗时会重叠，不能相加得到总核秒。

## 共享内存中的有效点和雅可比

设置 `K3_SHARED_ROWS=1` 开启直接读取。设为 0 或不设置可对照复制路径。两者都使用同一进程的 CPU 和 SpeRT 线程。原始去畸变点云已经直接使用同步后的 PCL 缓冲区。新的开关控制匹配与滤波间的两段额外数据整理。

1. 匹配任务按索引写入法向和有效标志，在所有分块完成后，按原顺序压实 32 位点索引。雅可比行从原始下采样点和法向读取，保留中间 float 的舍入。不会同时修改树。
2. 每个工作块负责独立的雅可比行，禁用的外参列预先清零，其余系数由该行写入者填满。所有工作块结束后，滤波器用只读的 12 列 Eigen 映射消费同一份 FP64 数据。映射不跨迭代，矩阵乘法与归约顺序不变。
3. `K3_TRACE=1` 时，退出记录 `K3_ROWS`。rows 是所有迭代累计的有效行数，point_bytes 是两份原 PCL 点的字节数，jacobian_bytes 是一行矩阵的字节数，gather_ns 包含索引或点整理、矩阵分配及初始清零。它不包含后续滤波器中的快照复制。逻辑拷贝减少量不可当作 DRAM 带宽或端到端加速比。

`tools/local_shm.xml` 只配置两个 ROS 进程之间的 Fast DDS 通信。CPU 与 A100 对同一进程缓冲区的访问由 SpeRT 任务屏障和写入范围控制，与该 XML 独立。

## 持续 10 Hz 与数值一致性

上面的启动命令保留原树布局。长时间运行可能发生整棵子树同步重建，不能承诺 100 ms 截止时间。以下为 K3 上单独评估的低抖动方案。

| 设置 | 作用 |
| --- | --- |
| `K3_RT_INPUT=1` | 独立接收执行器。扫描和 IMU 齐备后唤醒建图线程。服务与建图串行，保留原同步判据和队列容量 |
| `K3_RT_MATCH=1` | 同一帧内复用不变的旋转和已拟合的 FP64 平面。重新搜索或近邻次序与 XYZ 改变时重新拟合，每次都重算残差 |
| `K3_MATCH_HYBRID=1`、`K3_MATCH_HOSTS=3` | A100 并行处理匹配时允许 X100 协作。至少 32 个块才增加主机线程。主机工人总数上限为 1 至 4，受 OpenMP 上限约束 |
| `K3_RT_SEARCH=host` | 分开投影、树查询、残差三步，强制所有树查询留在 X100，另外两步仍可并行。未设置时由混合任务按不重叠的点块调度 |
| `K3_A100_STAGES=match,deskew,jacobian,classify` | 逐点匹配、去畸变、雅可比和入图分类可用 A100。PCL 体素、滤波、按序写树和重建留 X100。仅指定 classify 时不卸载写树，insert 或 all 会包含分类并卸载写树 |
| `K3_RT_TREE=exact` | 同步树使用轻量近邻堆、复用缓冲和有序回收。保留原重建触发条件和树布局 |
| `K3_RT_TREE=1`、`K3_TREE_LIMIT=256` | 试验局部重平衡。阈值可取 32 至 4096，默认 4096。较大的枝保留有效点并继续在小枝内维护，深度达到 48 时仍可触发大重建。树形、等距点顺序和后续估计可能变化，与 exact 单独对照 |
| `K3_RT_POSE=1` | 初始化建图或本次滤波及 ZUPT 完成后立即提交真实估计。保序写树仍在下帧之前完成 |
| `K3_POSE_DELAY_MS=65` | 可选独立发布线程，按首个有效扫描的处理起点和传感器时间差设定发布时间。0 直接发布，允许 1 至 99。迟到的真实结果立即发，不外推、插值或补发旧位姿。等待计入延迟。仅用于连续输入 |

同机验证时，可让播放器和建图进程使用同一份 Fast DDS 共享内存配置。该 XML 只用于本机，不适合跨机网络输入。保持原始 IMU、点数、扫描频率、迭代次数、滤波与写入次序。延迟从点云发出前到收到对应位姿，不含雷达自身一帧采集时间。手动启用的 65 ms 是相位目标，不能当作一项无成本的计算优化。

```bash
source /opt/ros/humble/setup.bash
export C01="$HOME/k3_slam/ws/src/fastlio/rosbag/c01_new"
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/local_shm.xml"
export K3_RT_INPUT=1 K3_RT_MATCH=1 K3_RT_POSE=1 K3_RT_TREE=1 K3_TREE_LIMIT=256
export K3_MATCH_HYBRID=1 K3_MATCH_HOSTS=3 K3_POSE_DELAY_MS=65
id="live_$(date +%s)"
taskset -c 6 python3 -B tools/replay.py "$C01" "results/$id" --x 4 --a 8 \
  --stages match,deskew,jacobian,classify --continuous
python3 -B tools/verify.py "results/$id"
python3 -B tools/cadence.py "results/$id" --strict --gap-tolerance-ms 5
```

严格模式检查每帧真实发布时间间隔为 100 ± 5 ms，单帧发布和接收延迟均不超过 100 ms。该容差为可调的软实时测试条件。另看接收间隔、实际输入间隔、排队峰值、迟到次数和原始日志。启用独立发布时 K3_FRAME 中 published_ns 是提交时刻，K3_OUTPUT 才是实际发布完成时间。结束时把最后一帧写图计入核秒。可以用同一树设置的 `--a 0` 做纯 X100 对照。用相同录包和不同输出目录调用 verify.py 同时核对两次完整轨迹和局部地图。运行下文的旧基准请另开终端，避免继承实时测试配置。

## 回放与验证

录包数据库不进入 Git。以下回放需停止外部建图，使用空闲 ROS 域。默认把播放器绑至 X100 核 6，待测进程仅能使用指定的 1 至 4 个 X100 和获授权的 A100。`tools/replay.py` 直接向 ROS 2 发布 SQLite 中的原始 CDR 消息。逐帧回放在初始化阶段后等待上一帧位姿。`--continuous` 按点云传感器时间差发帧，IMU 提前送达以覆盖当前扫描。两者都保留原始消息时间戳。

```bash
source /opt/ros/humble/setup.bash
export C01="$HOME/k3_slam/ws/src/fastlio/rosbag/c01_new"
export MID="$HOME/k3_slam/ws/src/fastlio/rosbag/mid360_03"
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
id="trial_$(date +%s)"
bash tools/study.sh "$id" pair
python3 -B tools/verify.py "results/${id}_c0" "results/${id}_c8"
bash tools/study.sh "$id" widths
bash tools/study.sh "$id" stages
bash tools/study.sh "$id" motion
C01="$MID" bash tools/study.sh "${id}_mid" x100
```

- `pair` 对照同一程序的 X100 和 8 核 A100。`widths` 和 `stages` 为控制实验时长默认只跑相同的前 120 帧，设置 `N_FRAMES=0` 可对每档跑完整录包。`x100` 在 1 至 4 个 X100 核上按相反顺序复测自动模式。`motion` 做连续输入及第二路线复测。
- 延迟从发送点云前的单调时钟时间至收到相应局部位姿，包含传输和调度。X100 核秒为进程用户态和内核态时间减去仅绑定 A100 的线程调度时间。计量时关闭空闲释放，在保存地图前结束测量。
- 本项目的回放器针对两份指定录包及下面的仿真数据，预期前 11 帧为初始化。其他设备可自行通过节点输入话题运行，不能沿用这里的帧数验收标准。

```bash
python3 -B tools/synthetic_bag.py make "/tmp/$id" --frames 120 --distance 3
C01="/tmp/$id" bash tools/study.sh "${id}_sim" pair
python3 -B tools/synthetic_bag.py check "/tmp/$id/truth.csv" "results/${id}_sim_c8/slam_odom.csv"
```

仿真只检查已知运动下的里程计误差。真实的两条路线无独立真值，按同时间戳轨迹、输入完整性及局部地图一致性检查。

使用 colcon 隔离安装时，先加载工作区的 `install/setup.bash`，回放器可通过 `--exe "$(ros2 pkg prefix fastlio2rv)/lib/fastlio2rv/odometry_node"` 指向节点。批量脚本可用 `NPU_BIN` 覆盖路径。

## 来源

独立快照保留来源项目 FASTLIO2_SAM_LC 的 LICENSE、IKFoM 头文件中的版权与许可声明和工作区的 ikd-Tree 实现。新代码包括独立里程计入口、K3 运行库、重放与验证程序。第三方代码遵循各自原始许可。

详见[第三方代码说明](THIRD_PARTY_NOTICES.md)。
