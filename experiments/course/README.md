# 连续三门的规划与反馈时延实验

[实验结果](Findings.md) · [文献与贡献核查](PriorArt.md) · [实验协议与修订](protocol.md) · [硬件和日志](Hardware.md) · [结果图](results/overview.png)

沿用用户复现的 [ZJU FAST Lab EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner)、原 SO(3) 控制器和四旋翼动力学。直接调用 [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) 中的优化器和 MINCO，原始头文件、许可证与哈希在 third_party。研究增量包括连续穿门与消息回放、门心约束样条、两次因果修正的迁移、外部方法适配和配对评估。未改原始 ROS 启动项。

## 实验入口

- simulate.cpp 每段重建参考。上一段的末端参考状态作为下一段拼接条件，实际飞行、控制、估计和消息状态保留。参考求解使用已知门几何，在线修正仅访问已送达测量、控制器历史和当前门。没有用真实飞行误差重置每段起点。它验证分段规划和段内更新，未运行未知环境的全套感知与自动重规划状态机。
- reference.cpp 直接调用 GCOPTER_PolytopeSFC 和 MINCO_S3NU。前者的已知几何走廊由本实验指定，时间权重 10，每段保留优化时长并向上取整到毫秒。后者固定两段各 2 s。参数详见源码。EGO 使用 ../online/bridge.cpp 中的局部反弹求解器，原始目标允许绕过柱子。各方法的目标函数与约束不同。
- smooth.h 为固定时间三次均匀 B 样条求解最小积分平方 jerk 的横向控制点。结点间隔 0.25 s。首尾各三个点的横坐标保持匀速、横向坐标为零。令 A 为 16 段三阶差分矩阵的自由列，h 为过门时刻在自由点上的样条基值，y 为扣除半径后的门心偏移。求解 (AᵀA)u=h，设置自由横向坐标 q=yu/(hᵀu)。二次型正定，因零三阶差分序列为二次序列，前三点固定为零时只剩零解。平滑基线直接执行 q。平滑双次版在 1.45、1.70 s 分别通过 [冻结模型](../recenter/Methods.md) 修正尚未执行的控制点。修正后重新检查动力学与障碍约束，不再声称曲线仍最小化 jerk。这两个变体绕过 EGO 求解器。
- 原双次版、一次版、最大净空和树模型共享 EGO 候选和居中补救。把末端控制点恢复到共同拼接条件，纵向减速位移在第 15 号控制点后归零。拒绝不合格候选。无单门放行筛选。平滑版无 EGO 补救路径。
- ros_trace.py 测试本机 ROS 1 回环。schedules.py 按各地图独立相移循环使用时序，按 FIFO 和 5 ms 控制周期向上取整。额外延迟施加于第 600 ms 起生成的消息。时间戳存储单位为 ns，调度表为 ms。主试验与干预试验共享首组时序，独立复核使用第二组。

## 只复算结果

在本目录运行。recount.py 仅使用标准库。完整审计使用 Python 3.12、Git、Noto Sans CJK JP 字体及 requirements.txt。verify.sh 从归档的原始记录重算调度、统计表、几何抽查和图，会覆盖相应派生文件。pilot_summary 与 repeat 仅为历史记录。

```bash
python3 recount.py
python3 -m pip install -r requirements.txt
bash verify.sh
```

## 从完整仓库重跑

Debian 13 amd64，保留 trixie apt 索引，安装 g++、make 等编译工具。在独立副本的 experiments/course 目录运行。导航脚本会下载并展开本地依赖。仿真使用归档时序。默认采用两组 ROS master，输出目录必须是新目录。机器负载可能影响原 A* 的墙钟超时和计时。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
bash ../navigation/build_debian.sh
bash build.sh
python3 schedules.py
python3 schedules.py --confirm
bash collect.sh build/main 8101 8460
python3 analyze.py build/main
bash matched.sh build/paired
python3 paired.py build/paired
bash matched.sh build/replica
python3 compare_repeat.py build/paired build/replica
bash matched.sh build/newmaps confirm
python3 paired.py --confirm build/newmaps
bash verify.sh
```

如需重采时序，在执行仿真前另运行以下命令。在新副本中做，随后重跑对应仿真。重新采集的主机调度时刻一般会不同。

```bash
(source ../navigation/build/setup && TRACE_SEED=675807 python3 ros_trace.py build/ros_a)
(source ../navigation/build/setup && TRACE_SEED=376515 python3 ros_trace.py build/ros_b)
python3 schedules.py build/ros_a/trace.csv
python3 schedules.py --confirm build/ros_b/trace.csv
```

## 数据约定

results 下无前缀为主试验，matched_ 为配对干预。confirm 子目录单独保存独立复核。每个 episodes 行是一图一算法一次飞行，gap 和 ref 为实际和参考对每门两柱的最小有符号净空，单位米。未执行部分可能保留极大占位值，均值只取三段都执行的任务。decisions 的 a、b 为毫米，us1、us2 为微秒。trace 是每 30 个种子抽一个的 100 Hz 平面位置，transport_raw 是独立消息实验。missions 为派生指标。effects 的比率差以百分点表示，gap_mm 为毫米，loss_mm 为整条参考最小净空减实际最小净空，worst_loss_mm 为逐门损失的最大值，两者可能不同。interaction 比较两种方法从 0 到 100 ms 的变化量。bootstrap 区间条件于这两批时序，仅按地图重采样。
