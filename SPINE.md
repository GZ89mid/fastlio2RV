# K3 前端 FP64 矩阵优化

本实验在 FASTLIO2 滤波更新内使用 SpineKernel 的一个本地 RVV 扩展。只编译该扩展源文件。无需完整推理框架、SpineTriton 或模型。保留原有独立前端、ROS 话题、扫描和 IMU 处理。默认构建不依赖 SpineKernel，构建扩展后默认关闭，运行时可以按进程切换。

## 数学与实现

- 每次迭代完成雅可比写入后，X100 用 FP64 NC 绝对值最大归约检查列主序雅可比的末四列和前八列。RVV 使用无符号位模式先清除符号再做最大归约，保留次正规值。NaN、无穷大都会拒绝压缩。
- 测量行数至少 128、状态维度 23、末四列逐个为零且前八列有限时，用前八列计算 `HᵀH` 的左上 8×8 块，其他元素置零。增益计算沿用同一个逆矩阵，检查相关元素有限后对 `P[:,0:8] H[:,0:8]ᵀ` 做乘法。仍然保留完整 12 列雅可比和 23 维状态。矩阵乘法使用 Eigen。没有将 FP32 ReduceSum 或低精度 IME 用于滤波。
- 八列保留现有 K3 编译器的乘加分组。实验中仅保留六列会改变末位。固定 8×8 目的矩阵避免 Eigen 对长行自动切换到多线程求和。切换 Eigen 版本、编译器和向量化参数后需重新验收。
- `pool` 将大矩阵的输出列分给 SpeRT 共享核池，每块 128 列，尾部并入最后一块。块数不足 8 或没有可用工作核时在 X100 计算。所有列完成后再按原序乘以残差。未删减任何输入、滤波迭代、观测或外参。启用外参估计且末四列有非零值时走原始路径。

## 可复现构建

在 K3 上可直接用 `bash tools/k3.sh build` 从本仓库的 `tools/spine-fp64.patch` 离线构建扩展，再用 `bash tools/k3.sh run c01` 启用共享行、混合匹配及 FP64 核池。见 [K3 推荐配置](README.md)。以下步骤保留单独的上游源码树供开发和切换 off、host、pool 对照，采用普通的 `build/` 与 `install/`。

在 K3 的前端仓库根目录运行。主机依赖见 README。使用独立源码目录以保留原部署。补丁仅在官方基线尚未加入扩展时应用一次。

```bash
git clone https://github.com/spacemit-com/spine-kernel.git ../spine-fp64
git -C ../spine-fp64 checkout --detach 00a592aedc74943edfd7e22deaebedfcbeddd6f2
git -C ../spine-fp64 apply --check "$PWD/tools/spine-fp64.patch"
git -C ../spine-fp64 apply "$PWD/tools/spine-fp64.patch"
export FASTLIO_SPINE_ROOT="$(realpath ../spine-fp64)"
(cd "$FASTLIO_SPINE_ROOT" && g++ -O2 -std=c++17 -march=rv64gcv -Isrc/rvv tests/rvv_absmax_f64_check.cc src/rvv/spe_reduce_absmax_nc_f64.cc -o check && ./check)
JOBS=4 bash tools/build.sh
```

源码有本地扩展时，直接设置 `FASTLIO_SPINE_ROOT` 为对应绝对路径。RVV 编译参数只对新增算子生效。未设置构建路径时保留常规构建。测试要求支持 RVV 的 K3。运行时设置 `K3_SPINE_FILTER=off`、`host` 或 `pool`。核池模式还需将 `gain` 加入 `K3_A100_STAGES`，并启用已有的 SpeRT 核池。其他前端任务仍按原配置执行。

## 对照和验收

```bash
export K="$HOME/k3_slam"
id="fp64_$(date +%Y%m%d_%H%M%S)"
bash tools/bench_spine.sh "$K/results/${id}_micro"
bash tools/replay_spine.sh "${id}_short" 120 off host pool
bash tools/replay_spine.sh "${id}_full" 0 off pool host
python3 -B tools/compare_spine.py "$K"/results/"${id}_full"_* > "$K/results/${id}.csv"
```

录包目录为 `$K/ws/src/fastlio/rosbag/c01_new`。对照限制 4 个 X100、8 个 A100，固定 65 ms 发布相位和局部树，使用同一二进制。off 仅关掉新增滤波优化，已有前端任务仍在用 A100。短测只做诊断。核对 1,154 帧输入、23,055 条 IMU、1,143 条位姿和 TF、轨迹与地图 SHA-256。发布与接收间隔分别核对 95–105 ms，逐帧延迟核对 100 ms。比较结果中的 mapping 指滤波等建图处理时间，receive 包含固定发布等待和同机 ROS 通信。

独立微基准按固定种子生成六个有效列，检查两个乘积的逐位一致性，预热 6 轮后按 AB/BA 交替计时 16 轮。CSV 的 ns 为每轮多次调用总时间，除以 reps 得到单次耗时。测量包含归约、两个矩阵计算和必要的任务调度，排除状态求逆和传感器处理。整包回放才反映前端实际收益。
