# 七机 DMPC · C++ 预测与 ROS 2 执行

在原七机 X3 仿真上加入 C++ 轨迹预测和 ROS 2 速度执行。双机和七机空场由 C++ 生成领机预测轨迹，正式 Case 1 由 C++ 计算邻机预测和评估求解后的轨迹。CasADi/IPOPT 负责优化求解，七个 `rclcpp` 节点负责各自的限速、机体系速度转换和指令发布。

## 构建与复跑

使用 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、C++17 和 colcon。先加载 Jazzy 环境，准备 `ros_gz`、Python 虚拟环境及 Gazebo Fuel 的 X3 UAV 第 4 版资源。 [环境和资源准备](../README.md#复跑)

从仓库根目录构建并运行完整的双障碍任务。

```bash
cd gazebo-case1
colcon --log-base .cpp-build/log build --base-paths x3_cpp_control \
    --build-base .cpp-build/build --install-base .cpp-build/install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source .cpp-build/install/setup.bash
bash run.sh dual --cpp
```

默认开启 Gazebo 窗口。后台复跑时可指定新输出目录。

```bash
bash run.sh dual --cpp --headless --exit-on-finish --output runs/dual_cpp
```

启动器默认使用 `gazebo-case1` 内的 `.venv`。已准备其他兼容的 CasADi 环境时，可通过 `CASE1_PYTHON` 指定对应的 Python。默认运行数据写入 `runs/`。启动时把模型与地形网格复制到临时场景目录，便于从包含中文的仓库路径运行。

## 预测和空场对照

以下命令在已构建并加载补充包的 `gazebo-case1` 目录运行。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
    .venv/bin/python x3_cpp_control/verify_x3_prediction.py \
    .cpp-build/build/x3_cpp_control/x3_prediction_check \
    --native-library .cpp-build/install/x3_cpp_control/lib/x3_cpp_control/libx3_prediction_native.so

bash x3_cpp_control/run_pair_dmpc.sh native pair_cpp.csv
bash x3_cpp_control/run_pair_dmpc.sh native-seven seven_cpp.csv
```

低速 X3 模型与 CasADi 在 10 组、130 个状态点上的最大绝对差值为 0。正式 Case 1 的动力学另用七架机初值与两个边界工况对照，共 81 个状态点，最大差值同为 0。两组验收阈值均为 `< 1e-9`。

| 实验 | 使用 C++ 领机轨迹的成功周期 | 末态队形误差 | 数据 |
|---|---:|---:|---|
| 双机空场 | 98/98 | 24.2 mm | [飞行](../results/cpp-supplement/pair.csv) · [在线预测核对](../results/cpp-supplement/pair_prediction.csv) |
| 七机空场 | 102/102 | 26.1 mm | [飞行](../results/cpp-supplement/seven.csv) |

## Case 1 双向航向角跨界回归测试

测试沿用正式 Case 1 的平面动力学，使用固定初值和 `0.3 s` 步长。航向依次为 `3.120000 → −3.118185 → 3.105000 rad`。参考轨迹须跨越正负两个边界。测试逐点比较 `x`、`y`、`v`、`yaw`，航向差按 `[-π, π)` 环绕，绝对误差阈值为 `1e-12`。

需要 CMake 3.16 或更新版本、C++17 编译器，以及已安装 NumPy 的 Python 3。可在 Ubuntu 24.04 或 WSL 中从仓库根目录运行。

```bash
cmake -S gazebo-case1/case1/cpp_dynamics -B build/case1-dynamics -DCMAKE_BUILD_TYPE=Release
cmake --build build/case1-dynamics
ctest --test-dir build/case1-dynamics --output-on-failure
```

把最后一条命令的 `--output-on-failure` 换成 `-V`，可以查看跨界序列和各分量最大误差。每次运行会在 `build/case1-dynamics/wrap-results/` 下生成独立的输入副本、Python 与 C++ 的 CSV 和误差摘要。测试可独立于 ROS 2、Gazebo 与 CasADi/IPOPT 运行。

本次验证的最大绝对差为 `0.000e+00`。在临时副本中把 C++ 环绕周期从 `2π` 改为 `π` 并重新编译后，CTest 在第 2 步（`0.60 s`）报告 `yaw` 超限。恢复源码并重新编译后再次通过。

固定输入和比较脚本：[wrap_case.json](../case1/cpp_dynamics/wrap_case.json)、[verify_wrap.py](../case1/cpp_dynamics/verify_wrap.py)。

## 完整任务验收

七架机完成起飞、入路、Case 1 成队、串联绕过两个集装箱和降落。两次 C++ 运行的五个成队事件顺序与归档基线一致。

| 指标 | 无界面 | 带 Gazebo 窗口 |
|---|---:|---:|
| 起飞至落地的仿真时间 | 333.66 s | 333.98 s |
| 成队末态槽位误差 | 22.8 mm | 17.3 mm |
| 避障最小机体净距 | 0.3751 m | 0.3751 m |
| C++ 轨迹预测调用次数 | 2,834 | 2,835 |
| 可行解降级次数 | 3 | 4 |
| 落地数量 | 7/7 | 7/7 |

[无界面运行摘要](../results/cpp-supplement/dual_headless/) · [带界面运行摘要](../results/cpp-supplement/dual_gui/) · [成队采样](../results/cpp-supplement/dual_gui/formation_metrics.csv) · [避障采样](../results/cpp-supplement/dual_gui/avoidance_metrics.csv)

验收范围为 Gazebo 中的缩比 X3 与已知静态障碍。间距为离散采样结果，求解器和仿真性能可用归档数据对照。 [原仿真基线与资产来源](../README.md)

## 代码入口

- [低速 X3 预测](src/x3_prediction.cpp)和 [Case 1 平面动力学](../case1/cpp_dynamics/dynamics.cpp)采用各自的仿真尺度。
- [ROS 2 速度执行](src/x3_velocity.cpp)使用各机里程计转换指令。 [单机示例](src/x3_waypoint.cpp)
- [双机在线对照节点](src/x3_prediction_audit.cpp)记录每周期的预测差值。 [双机和七机空场启动脚本](run_pair_dmpc.sh)
- [完整任务启动器](../run.sh)启动 Gazebo、桥接和飞行逻辑。 [飞行阶段代码](../case1/run_case1_full.py)
