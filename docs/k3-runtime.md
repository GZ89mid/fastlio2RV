# K3 运行与调优

[返回首页](../README.md) · [K3 预设脚本](../tools/k3.sh) · [FP64 滤波实现](../SPINE.md)

下面的命令都在仓库根目录执行。建议为每组实验打开新的 Bash 终端，避免继承其他运行的环境变量。升级旧版时使用新的构建与安装目录。

| 目标 | 启动入口 | 参数来源 |
| --- | --- | --- |
| 复现首页 55 ms 结果 | `bash tools/k3.sh replay` | 脚本固定 4 个 X100、最多 8 个 A100、FP64 核池和局部树 |
| 实时运行 PointCloud2 | `bash tools/k3.sh run` | 默认 `c01`，显式选择传感器后可追加 ROS 参数 |
| 调整核数、原树、ROS 命名空间或其他 YAML | `ros2 launch fastlio2rv odometry.launch.py` | 继承当前 shell 的调度选项，按 `mapping.yaml`、传感器配置、`params_file` 顺序覆盖 |
| 逐帧控制实验或短录包 | `tools/replay.py`、`tools/study.sh` | 分别指定 `--exe` 或 `NPU_BIN`，缺省查找普通 `install/` |

`tools/k3.sh` 会覆盖核数、阶段、混合匹配、树、共享行和滤波模式，并清除 `K3_RT_SEARCH`。例如，把 `K3_A100_CORES=0` 放在这个脚本前面不会关闭 A100。只改发布相位时可直接设置 `K3_POSE_DELAY_MS`（1–99 ms）。

## 构建选项

### 纯 CPU 构建

需要首页列出的 ROS 2 和 C++ 依赖，无需 SpeRT。该配置关闭整个 K3 前端扩展。它仍使用本仓库的 FAST-LIO2 实现，和首页的 SAMLC 原版基线有区别。

```bash
source /opt/ros/humble/setup.bash
FASTLIO_K3_FRONT=OFF FASTLIO_WITH_LIVOX=OFF \
  BUILD_DIR="$PWD/build-cpu" INSTALL_DIR="$PWD/install-cpu" bash tools/build.sh
source install-cpu/share/fastlio2rv/local_setup.bash
ros2 launch fastlio2rv odometry.launch.py profile:=c01 local_rate:=100.0
```

在已有 ROS 工作区内，也可以用 `colcon build --packages-select fastlio2rv --cmake-args -DFASTLIO_K3_FRONT=OFF`，随后加载工作区的 `install/setup.bash`。RISC-V 上的 `tools/build.sh` 以 RV64GC 编译主程序并关闭编译器自动向量化。外部库可能采用各自的优化。

### Livox CustomMsg

K3 快速构建只启用 PointCloud2。使用原生 `livox_ros_driver2/msg/CustomMsg` 时，先安装并加载 `livox_ros_driver2`，确认当前环境能找到该包。以下示例面向已安装 SpeRT 的 K3。

```bash
source /opt/ros/humble/setup.bash
ros2 pkg prefix livox_ros_driver2
FASTLIO_WITH_LIVOX=ON BUILD_DIR="$PWD/build-livox" INSTALL_DIR="$PWD/install-livox" bash tools/build.sh
source install-livox/share/fastlio2rv/local_setup.bash
ros2 launch fastlio2rv odometry.launch.py profile:=default local_rate:=100.0
```

显式选择 `profile:=default` 只加载 [mapping.yaml](../config/mapping.yaml)，使用 CustomMsg 输入。省略 `profile` 则加载 `c01`。普通 launch 不会自动设置加速预设。需要覆盖独立传感器标定时可传 `params_file:=/绝对路径/设备.yaml`。

### K3 原树模式

下面的普通构建默认启用 SpeRT，未设置 `FASTLIO_SPINE_ROOT` 时不编译 RVV 滤波扩展。使用 `exact` 保留原同步树的布局与触发条件，长时间运行仍可能因较大的同步重建而停顿。

```bash
source /opt/ros/humble/setup.bash
FASTLIO_WITH_LIVOX=OFF FASTLIO_SPINE_ROOT="" bash tools/build.sh
source install/share/fastlio2rv/local_setup.bash
K3_A100_CORES=8 K3_A100_STAGES=match,deskew,jacobian,classify \
  K3_RT_INPUT=1 K3_RT_MATCH=1 K3_RT_TREE=exact K3_RT_POSE=1 \
  K3_MATCH_HYBRID=1 K3_MATCH_HOSTS=3 OMP_NUM_THREADS=4 OMP_WAIT_POLICY=PASSIVE \
  taskset -c 0-3 ros2 launch fastlio2rv odometry.launch.py profile:=c01 local_rate:=100.0
```

## 传感器参数

在两份录包上，V65 和 MID-360 各保留自己的外参、话题和单位。两种 ROS 预设均默认启用[重力对齐](../README.md#重力对齐)与零速更新，近远分界为 3 m，每 3 个有效点保留 1 个。表内 `lio_builder` 参数的完整名称见 [V65 配置](../config/c01.yaml)、[通用配置](../config/mapping.yaml) 和 [C++ 默认值](../include/lio_builder/lio_builder.h)。

| 参数 | V65 精细 | MID-360 通用 |
| --- | ---: | ---: |
| `resolution`（远场和地图，m） | 0.05 | 0.20 |
| `near_resolution`（近场，m） | 0.20 | 0.40 |
| `huber_delta`（m） | 0.01 | 0，关闭 |
| `imu_gyro_cov` | 0.0004 | 0.01 |
| `zupt.sigma`（m/s） | 0.01 | 0.03 |
| `align_gravity`（启动时校正 roll 和 pitch） | `true`，由 c01.yaml 指定 | `true`，继承 mapping.yaml |

V65 这组值在 `c01_new` 上调整过。若要在 MID-360 的 PointCloud2 数据上试用相同的五项参数，可以用下面的单次覆盖方式。它只影响本次启动，保留 [MID-360 输入配置](../config/mid360_bag.yaml)。先验证标定、精度与算力余量，再决定是否用于长期部署。

```bash
bash tools/k3.sh run mid360_bag \
  -p lio_builder.resolution:=0.05 -p lio_builder.near_resolution:=0.20 \
  -p lio_builder.huber_delta:=0.01 -p lio_builder.imu_gyro_cov:=0.0004 \
  -p lio_builder.zupt.sigma:=0.01
```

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

多进程采用 Linux 抽象 Unix 域套接字作非阻塞容量计数，退出时自动释放。只对同一网络命名空间中使用本版库的进程有效。SpeRT 决定物理核。无关程序使用独立运行库时仍可能发生仲裁等待，无法保证硬实时。在 K3 构建后，使用 `INSTALL_DIR="$PWD/install-k3" bash tools/contention.sh /tmp/新的测试目录` 比较持有授权和空闲回收。嵌套阶段的任务耗时会重叠，不能相加得到总核秒。

## 共享内存中的有效点和雅可比

设置 `K3_SHARED_ROWS=1` 开启直接读取。设为 0 或不设置可对照复制路径。两者都使用同一进程的 CPU 和 SpeRT 线程。原始去畸变点云已经直接使用同步后的 PCL 缓冲区。这个开关控制匹配与滤波间的两段额外数据整理。

1. 匹配任务按索引写入法向和有效标志，在所有分块完成后，按原顺序压实 32 位点索引。雅可比行从原始下采样点和法向读取，保留中间 float 的舍入。不会同时修改树。
2. 每个工作块负责独立的雅可比行，禁用的外参列预先清零，其余系数由该行写入者填满。所有工作块结束后，滤波器用只读的 12 列 Eigen 映射消费同一份 FP64 数据。映射不跨迭代，矩阵乘法与归约顺序不变。
3. `K3_TRACE=1` 时，退出记录 `K3_ROWS`。rows 是所有迭代累计的有效行数，point_bytes 是两份原 PCL 点的字节数，jacobian_bytes 是一行矩阵的字节数，gather_ns 包含索引或点整理、矩阵分配及初始清零。它不包含后续滤波器中的快照复制。逻辑拷贝减少量不可当作 DRAM 带宽或端到端加速比。

`tools/local_shm.xml` 只配置两个 ROS 进程之间的 Fast DDS 通信。CPU 与 A100 对同一进程缓冲区的访问由 SpeRT 任务屏障和写入范围控制，与该 XML 独立。

## 持续 10 Hz 与数值一致性

下表描述节点环境变量。推荐脚本强制设置其中一部分，使用独立 launch 时可逐项控制。

| 设置 | 作用 |
| --- | --- |
| `K3_RT_INPUT=1` | 独立接收执行器。扫描和 IMU 齐备后唤醒建图线程。服务与建图串行，保留原同步判据和队列容量 |
| `K3_RT_MATCH=1` | 同一帧内复用不变的旋转和已拟合的 FP64 平面。重新搜索或近邻次序与 XYZ 改变时重新拟合，每次都重算残差 |
| `K3_MATCH_HYBRID=1`、`K3_MATCH_HOSTS=3` | A100 并行处理匹配时允许 X100 协作。至少 32 个块才增加主机线程。主机线程总数上限为 1 至 4，受 OpenMP 上限约束 |
| `K3_RT_SEARCH=host` | 分开投影、树查询、残差三步，强制所有树查询留在 X100，另外两步仍可并行。未设置时由混合任务按不重叠的点块调度 |
| `K3_A100_STAGES=match,deskew,jacobian,classify` | 逐点匹配、去畸变、雅可比和入图分类可用 A100。PCL 体素、滤波、按序写树和重建留 X100。仅指定 classify 时不卸载写树，insert 或 all 会包含分类并卸载写树 |
| `K3_RT_TREE=exact` | 同步树使用轻量近邻堆、复用缓冲和有序回收。保留原重建触发条件和树布局 |
| `K3_RT_TREE=1`、`K3_TREE_LIMIT=256` | 试验局部重平衡。阈值可取 32 至 4096，默认 4096。较大的枝保留有效点并继续在小枝内维护，深度达到 48 时仍可触发大重建。树形、等距点顺序和后续估计可能变化，与 exact 单独对照 |
| `K3_RT_POSE=1` | 初始化建图或本次滤波及 ZUPT 完成后立即提交真实估计。保序写树仍在下帧之前完成 |
| `K3_POSE_DELAY_MS=55` | 可选独立发布线程，按首个有效扫描的处理起点和传感器时间差设定发布时间。0 直接发布，允许 1 至 99。迟到的真实结果立即发，不外推、插值或补发旧位姿。等待计入延迟。仅用于连续输入 |

严格检查要求真实发布间隔为 100 ± 5 ms，发布和接收延迟均不超过 100 ms。接收间隔超限另计。启用独立发布时，`K3_FRAME` 的 `published_ns` 是提交时刻，`K3_OUTPUT` 才是实际发布完成时间。`K3_RT_INPUT=1` 时输入事件触发处理，`local_rate` 只用于定时器路径。

## 回放与验证

使用首页的 K3 构建及解压目录。下面示例假设环境变量 `bags` 指向同时包含 `c01_new/` 与 `mid360_03/` 的目录。先停止其他里程计，使用空闲 ROS 域。

### 发布相位对照

```bash
id=$(date +%Y%m%d_%H%M%S)
run55="results/${id}_55"
K3_POSE_DELAY_MS=55 bash tools/k3.sh replay "$bags/c01_new" "$run55"
K3_POSE_DELAY_MS=65 bash tools/k3.sh replay "$bags/c01_new" "results/${id}_65"
python3 -B tools/verify.py "results/${id}_55" "results/${id}_65"
```

`verify.py` 对多目录要求录包路径和输入窗口相同，轨迹、地图哈希也必须一致。适合检查只改发布相位的情况。树布局或算法参数有变化时，请单独校验每组输出，再按同一时间戳比较位姿。首页原版记录使用单独编译的 SAMLC 前端，仓库只提供那次运行的[汇总](c01-frontends.csv)和[逐帧测量](c01-poses.csv)。

点云近远场分流沿用原生表达式，避免为单独调用 FP32 归约而打包和回读。相关实验见[双雷达三路对照](https://github.com/spacemit-com/spacemit-open-contributions/pull/5)。默认滤波更新使用另一条 FP64 路径。

### 限核与阶段实验

[通用回放器](../tools/replay.py)直接发布 SQLite 里的原始 CDR 消息。逐帧模式在初始化后等待上一帧位姿，`--continuous` 按点云时间间隔发送并提前送达覆盖本帧的 IMU。通用脚本保留真实时间戳，按这两份录包前 11 帧初始化的约定校验。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
export C01="$bags/c01_new" MID="$bags/mid360_03"
export NPU_BIN="$PWD/install-k3/lib/fastlio2rv/odometry_node"
id="trial_$(date +%s)"
bash tools/study.sh "$id" pair
python3 -B tools/verify.py "results/${id}_c0" "results/${id}_c8"
```

[study.sh](../tools/study.sh) 的 `pair` 在同一程序中用 2 个 X100 逐帧对照 A100 上限 8 和 0，阶段选 `all`。只关闭 A100 仍会加载 SpeRT，测试目的和首页的连续 4+8 预设不同。需要测试特定阶段时，在同一终端按需选择以下命令。

```bash
bash tools/study.sh "$id" widths
bash tools/study.sh "$id" stages
bash tools/study.sh "$id" motion
C01="$MID" bash tools/study.sh "${id}_mid" x100
```

- `widths` 和 `stages` 默认仅使用前 120 帧，设置 `N_FRAMES=0` 可跑整包。`x100` 在 1–4 个 X100 核上按正反顺序测试 A100 自动模式。`motion` 包含连续输入和第二条路线。
- `tools/replay.py` 单独运行时，用 `--exe "$NPU_BIN"` 指向 K3 构建。使用 colcon 隔离安装时可以设置 `NPU_BIN="$(ros2 pkg prefix fastlio2rv)/lib/fastlio2rv/odometry_node"`。
- 原版性能的发布相位是 65 ms。[现有预设表](k3-preset.csv)的 `baseline` 为 fastlio2RV 的 65 ms 运行，和 SAMLC 原前端属于不同基线。要隔离新增滤波路径的贡献，参阅 [off、host、pool 对照](../SPINE.md)。

### 仿真轨迹

以下示例沿用上一节的环境和 `id`，生成已知运动的录包并用真值校验。实录没有独立真值。

```bash
python3 -B tools/synthetic_bag.py make "/tmp/$id" --frames 120 --distance 3
C01="/tmp/$id" bash tools/study.sh "${id}_sim" pair
python3 -B tools/synthetic_bag.py check "/tmp/$id/truth.csv" "results/${id}_sim_c8/slam_odom.csv"
```

### 核验与常见问题

```bash
run="$run55"  # 使用上面发布相位对照的 55 ms 输出目录
python3 -B tools/verify.py "$run"
python3 -B tools/cadence.py "$run" --strict --gap-tolerance-ms 5
grep -E 'K3_(FRONT|GRANTS|WORK|POOL|SPINE)' "$run/mapping.log"
```

| 现象 | 排查方法 |
| --- | --- |
| CMake 找不到 SpeRT 或硬件测试失败 | 检查 `spert.hpp`、`libspert.so`、驱动和 `cat /proc/device-tree/model`。核池检查 SpacemiT K3、SpeRT 后端和向量长度，实际工作核应在 8–15，`vlenb=128` |
| 已启动却没有位姿 | 用 `ros2 topic info -v /skylandx/lidar` 检查话题类型和 QoS。检查同一 ROS 域、点时间字段、IMU 单位、首段重力初始化和 IMU 覆盖。MID-360 换用对应话题 |
| 回放提示无增益派发 | 查看 `K3_SPINE` 和 `K3_POOL stage=gain`。完整预设要求实际发生 A100 增益计算，短片段或不同观测可能达不到门槛 |
| 频率接近 10 Hz 但仍卡顿 | 在 `cadence.json` 看 `publish_gap_ms`、`receive_gap_ms`、`latency_ms` 和 `peak_pending`。跟踪单帧时用 `latency.csv`，核对同机 DDS 和额外点云订阅负载 |
| 保存局部地图失败 | 使用已有父目录和新的文件名，保持 `lio_builder.async_map_rebuild=false`。地图只在正常退出时保存 |
| 启动时程序校验不通过 | 重新运行 `bash tools/k3.sh build`。预设节点和配套核池库要来自同一安装目录 |
