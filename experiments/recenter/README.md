# 双时刻净空平衡规划器

[实验报告](Findings.md) · [算法与公式](Methods.md) · [实验记录](protocol.md) · [结果图](results/overview.png)

此研究实现依赖用户复现的 [ZJU FAST Lab EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner)。保留其地图、搜索、B 样条反弹优化及原作者归属。复用本仓库 [EGO 接口](../online/bridge.cpp)、[延后分叉候选](../decision/routes.h)、[固定双窗观察器](../disturbance/observer.h) 和 [二次状态外推](../links/horizon.h)。本目录新增连续两次修正、闭环响应估计、放行判断及匹配验证。未改默认 ROS launch。适用范围为已知双柱单门的数值仿真。

## 入口

- planner.h 定义有向净空、可行位移、拼接检查和起飞前判断。online.h 中的 decide 是 C++ 在线调用，先调用阶段 0，保留修改后的控制点和 Decision，在阶段 1 再调用。simulate.cpp 中的 sense 展示如何从已送达样本和控制历史构造输入。输入按柱 0 的方向统一符号。运行时不拟合模型。
- fit.py 基于训练地图估计两种控制点响应以及两个偏差回归器，并导出 build/recenter.inc。模型保存在 results/models.json，含完整系数与树。包含固定离散提升树对照。
- admission.py 仅从校准地图计算门槛，screen.py 在全新的本地 ROS master 上启用实际筛选，仿真入口在闭环执行前判断是否起飞。结果中每个拒绝地图的六个试验均计为未完成。筛选只适用于这里的门宽和机体半径约定。

## 已有数据复算

使用 Python 3.12、requirements.txt 中的版本和 Noto Sans CJK JP 字体。以下命令在本目录运行。仅核算关键计数不需要第三方包。完整验证会重写模型和统计表，建议保留原始副本。

```bash
python3 recount.py
python3 -m pip install -r requirements.txt
bash verify.sh
```

## 完整包闭环重跑

Debian 13 amd64，需有 trixie 软件源、apt 索引、g++、make 和可用 Python 环境。导航脚本在本地构建目录展开 ROS 1 依赖。已构建时可略过第一步。每次收集需新的输出目录。主试验和放行验证分别使用两组独立本地 ROS master。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
bash ../navigation/build_debian.sh
python3 queues.py
bash build.sh
bash collect.sh build/training_run 7001 7216
python3 fit.py build/training_run
bash build.sh live
LIVE=1 bash collect.sh build/test_run 7217 7936
python3 analysis.py build/test_run
python3 admission.py
bash build.sh screen
python3 screen.py build/screen_run
bash verify.sh
```

A* 仍有墙钟超时，编译器、机器负载及库版本可能影响候选与计时。训练数据使用 13 位有效数字的 CSV。用已导出模型做筛选或完整飞行时，请使用同批配置和相同特征顺序。

## 结果目录

- train 与 test 前缀记录地图、原始候选的两侧参考几何和逐次闭环飞行。test 内的四组是主测试、外推、校准、独立验证，按种子划分。原始 g0、g1、ref0、ref1 以米为单位。a、b、bias1、bias2 以毫米为单位。cross_ms 为仿真穿门时刻，us1、us2 为两次局部决策耗时，单位微秒。delays.csv 为每图基础消息到达时间。
- summary、contrasts、timing 和 endpoints 为全放行数据。hit、safe、success2100 等比率为百分数，差值为百分点，gap 为毫米。success 为按时安全完成数。admission 与 admission_contrasts 给出不同规则的校准后比较，launches 与 screened 是 C++ 重新执行筛选的记录。revision1 仅保留数值修订前的历史计数，不并入主要结果。
