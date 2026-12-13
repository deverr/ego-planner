# EGO 局部规划后的时延裕量筛选

[实验结果](Findings.md) · [试验计划](protocol.md) · [上一轮模型及其局限](../clearance/Findings.md)

在用户复现仓库 45574fb 的基础上，调用 ZJU FAST Lab 原版 EGO 的 GridMap、A*、BsplineOptimizer::initControlPoints、BsplineOptimizeTrajRebound 与 UniformBspline。在局部轨迹产生后接入新筛选器，再把选中的曲线交给 SO(3) 控制和四旋翼动力学。实现仅在这个仿真驱动中启用，没有修改原有 ROS launch 的默认行为。

## 接入方式

- bridge.cpp 载入 ROS 1 参数、栅格地图、搜索和反弹优化器。局部坐标原点在当前门的轴线中点所在的 x 平面上，沿原始世界 y 轴，栅格分辨率 5 cm。用柱半径加 33 cm 填入膨胀占据栅格，按格心判定。A* 步长 10 cm，原 EGO 优化器软距离 dist0=0.5 m。在相同地图和输入下比较各方法。EGO 原输出指这个统一地图配置下未经筛选的曲线。
- online.cpp 在持续的动力学仿真中，于 0、4、8 s 调用规划。每次只载入当前一对柱，规划 5 s，执行前 4、4、5 s。把上一段在拼接处的三个控制点平移到局部系，下一段从参考位置、速度、加速度连续接续。使用名义航线 x 进度，初始直线速度 2.25–3.20 m/s，起始速度已匹配参考。终点是 13 s 的通过点，没有起飞、刹停和悬停要求。
- selector.h 在初始控制多边形和 EGO 输出之间按 0.02 步长取 α=0…1.28，共 65 个候选，Q = Q初始 + α(Q原输出 − Q初始)。筛选不翻转绕行侧。通过导数控制多边形限制速度不超过 4.3 m/s，前向速度至少 1 m/s，平面加速度不超过 2.8 m/s²。最近点先以 50 ms 间隔粗查，再局部三分搜索。两侧都要求最近时刻在 1–4 s 内，距柱表面的额外空间至少为模型裕量加 1 mm 数值余量。选择可行候选中控制多边形最短的曲线，保留首尾三个控制点。最近点搜索为数值近似，没有全局最小值证明。
- export.py 读取上一轮冻结的 robust_models.json，生成 C++ 内联权重。计算最近点朝柱轴的单位法向、参考速度及过去 1 s 内每隔 250 ms 的参考加速度。各门各侧单独计算，再对所有候选应用规则。未在这些地图上重新拟合。此前针对单次通过的覆盖性质不能自动推广到优化后选出的多段轨迹。
- 低层仿真沿用前一轮动力学积分、SO(3)、混控器、观测噪声与保序时延队列，1 kHz 动力学、200 Hz 里程计与控制、100 Hz 位置指令。控制器收到延迟状态。规划与控制分开，局部规划基于前一段参考和当前门的准确位置，未使用真实飞行横向偏差修正重规划起点。求解时暂停数值时钟，原 A* 的墙钟超时仍启用。只有评分器能访问全图，按每毫秒线段到所有柱轴的最小水平距离检查触及。没有接触力，未模拟完整点云、遮挡、ROS 消息调度、通信丢包、真实飞控或规划计算造成的额外时延。

## 结果口径

每个 episode 是一个任务，三道门都完成、最终误差不超过 0.5 m、最小实际额外距离为正才计入 safe。contact 记录所有已飞前缀中的触及，可能与后续失败重叠。no_candidate 只代表当前生成的候选不满足规则，不能认定真实地图无路可行。任务提前中止时不把缺失净空计为零。三种时延在同一地图上配对，重采样单位为地图。附加窄门用了与主试验不重复的种子，单独报告。

| 数据文件 | 含义 |
|---|---|
| episodes.csv | 单次任务状态、已飞路程、实际和参考最小额外距离、跟踪误差、观测年龄、拼接误差 |
| gates.csv | 各次规划输入、可行候选数、缩放系数、两侧最大要求裕量、最小剩余量、求解和筛选墙钟耗时 |
| trace.csv | 每批首张地图的轨迹抽样，间隔 20 ms |
| parity.csv | C++ 与 Python 对照输入编号、配置和输出 |
| summary.csv | 分控制与时延汇总，all 为三种条件汇总 |
| contrast.csv | 含时延模型减基线。delta_pp 为百分点，长度与净空差按共同无触及完成任务计算，单位 cm |
| timing.csv | 每门的求解和筛选耗时，单位 ms |

主试验在 results，追加对照在 results/narrow。距离与速度默认 SI 制。门的全局横坐标 x = speed × (2 + 4 × stage)，纵坐标和半径见 gates.csv。没有保留每毫秒的原始电机数据。

## 复现

在本目录运行。只重算统计需要 Python 3、NumPy、pandas、matplotlib 和同仓库的 clearance 目录。图建议安装 Noto Sans CJK。

```bash
python3 analyze.py
python3 analyze.py --narrow
python3 plot.py
```

重新运行仿真使用 Debian 13 amd64 环境和前一轮 ROS 编译缓存。按 [导航说明](../navigation/README.md) 准备依赖。没有缓存时，先从本目录执行以下首条命令。每批启动两个独立的本地 ROS master。使用新目录保存运行日志，分析命令会更新对应结果表。

```bash
bash ../navigation/build_debian.sh
bash build.sh
bash collect.sh build/new_main
python3 analyze.py build/new_main
bash collect.sh build/new_narrow narrow
python3 analyze.py build/new_narrow --narrow
python3 plot.py
```

测试使用仿真专用环境。实际运行中未启用常规 ROS FSM、RViz 或真实硬件。编译路径复用了缓存下的 EGO 和 ROS 依赖目标文件。耗时取决于机器负载，未做实时截止时间保证。
