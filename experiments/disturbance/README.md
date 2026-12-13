# 延迟反馈与扰动变化下的规划净空

[研究结果](Findings.md) · [试验设计](protocol.md) · [核心图表](results/evidence.png) · [数据审计](results/audit.json)

以用户对 [浙江大学 FAST Lab EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) 的复现和研究分支提交 55e8df2 为基线。上游栅格、A*、B 样条优化器、SO(3) 控制和四旋翼仿真保留各自归属。新增的估计器、仿真驱动和分析在本目录，不改变默认 ROS 启动路径。

## 只复核统计

结果包可独立运行。在本目录使用 Python 3.10+、NumPy、pandas、matplotlib 和 Noto Sans CJK 字体。命令在原目录重建统计表和图片，建议用解压副本。全部输入数据已包含。

```bash
bash verify.sh
```

verify.sh 重建三批汇总、配对分析和门槛试验。recount.py 使用标准库按列名独立检查两根柱的实际净空和触碰计数。audit.py 用释放时间重建消息年龄，利用保存的速度和控制指令在 Python 中重放补偿器，并检查真实力只在指定时间切换。所有随机化均可按地图种子复现。

## 重跑 C++ 仿真

需完整研究包和 Debian 13 amd64 依赖，详见[导航实验](../navigation/README.md)。第一步仅在缺少编译缓存时执行。每个收集脚本启动两个独立本地 ROS master，输出目录必须不存在。原搜索保留墙钟超时，机器负载可能影响搜索结果。分析脚本针对本轮地图数和完整候选条件做一致性断言，若出现新缺失图，应先检查求解日志，不应默默删图。

```bash
bash ../navigation/build_debian.sh
export OPENBLAS_NUM_THREADS=1
python3 queues.py
bash build.sh
bash collect.sh build/new_study 4101 4340
bash collect.sh build/new_variable 4401 4540
bash collect.sh build/new_holdout 4601 4720
python3 analyze.py build/new_study
python3 analyze.py --variable build/new_variable
python3 analyze.py --holdout build/new_holdout
bash verify.sh
```

## 数据流与算法

- simulate.cpp 复用 [retime 候选](../retime/candidates.h) 和 [选路器](../retime/policy.h)。仿真开始时参考速度 2.25–3.20 m/s，门宽比 0.66 m 的机体直径多 25–105 mm。初始池为空时启用中心线补救。所有候选均在门内，1.25 s 选路，检查位置、速度、加速度连续。仿真执行 4 s。规划时仿真时钟暂停。
- 动力学 1 kHz，里程计和反馈 200 Hz，参考更新 100 Hz。位置、速度观测噪声标准差为 2 mm、0.02 m/s。queues.py 生成 57 ± 42 ms 正弦漂移叠加抖动的 slow 和六次时延脉冲的 burst，均向上取整为 5 ms 整数倍并保持 FIFO。KF10 只在预测范围内外推，时延超过 120 ms 回退原观测。每张图两种反馈共用相同的时延与噪声序列。
- observer.h 仅使用已经送达的带时间戳速度和已发出的侧向力指令。小角度近似下，预期侧向推力 F 满足 τJ F''' + J F'' + 0.07 F' + F = u，其中 J=0.00264、τ=1/30 s，u 为已发出的指令。以 1 ms 步长积分并保存冲量。忽略姿态大角度耦合。失配组仅使真实仿真电机响应变慢。
- 对每个观测时刻，计算侧向动量加累计阻力冲量，减去估计推力冲量。在窗口内用最小二乘拟合该量相对时间的斜率，得到平均外力估计。速度用原始已送达样本，未读真实动量、姿态、加速度或外力。源时间对齐将指令积分截止时刻置于最后一条已送达观测的采集时间。current 对照将同长度指令窗口放在当前控制时刻。FIFO 一次送达多个样本时逐个计入，滤波用实际跨越的源时间。
- 长窗 300 ms 加 60 ms 一阶低通，短窗 160 ms 加 20 ms 一阶低通。近似等效滞后分别是 210 和 100 ms。设长短估计分别为 S 和 F，超前修正为 S + k(F − S)。固定 k = 0.270/0.110，变化增益 k = min(3, (0.210 + a)/0.110)，a 是最新消息年龄，单位秒。该外推来自缓变信号的一阶近似，阶跃附近不保证精度。两窗满 300 ms 后开始更新。限幅 ±0.35 N，短时可能饱和。
- 通过把侧向位置控制目标减去估计力除以 5.7 N/m 来施加修正。原 SO(3) 反馈包含非线性加速度项，所以该偏置与直接减去同等推力不完全相同。上层参考几何和评分权重不变。locked 复用同图同场景基线在分叉时刻选出的编号，诊断保持路线不变时的控制收益。积分基线按控制器可见位置误差积分，增益为 4 N/(m·s)，限幅相同。
- 净空为实际位置与柱轴的最小水平距离减柱半径和机体半径，每个 1 ms 位置线段都检查。两侧任一实际净空不大于零即为触碰。没有模拟碰撞动力学。参考净空减实际净空为有符号损失。margin.py 仅离线检查净空门槛，拒绝不代表执行了停车。几何和质量已知，外力方向固定在世界 y 轴，不覆盖三维风、遮挡或飞控硬件时序。

## 文件与计分

results 下第一批文件无前缀，variable_ 为随机切换批次，holdout_ 为最终验证批次。模型快照 models.json 与上一轮一致。delays.csv 记录 800 个源样本相应的释放时刻，单位 ms。

| 文件 | 内容 |
|---|---|
| maps.csv | 地图、门宽、补救前候选数 primary、外力初始符号和切换时刻 |
| trials.csv.gz | 每次飞行一行。action 为实际选择，preferred 为独立评分偏好。gap 和 actual0、actual1 单位 m。estimate 为决策附近的补偿值。pre_mae 和 post_mae 为 0.70–1.25 s、1.65–2.15 s 平均绝对补偿误差，单位 N |
| trace.csv.gz | 抽样时间序列，每 5 ms 一条。received 为累计已送达数。vy 和 speed 为带噪观测，重放时按 received 截止。force 是审计标签，applied 是补偿量 |
| summary.csv、contrasts.csv | 分条件计数及方法减对照的差值。both 合并两种时延，touch_pp 为触碰率百分点差，负值表示触碰更少 |
| by_route.csv、paired.csv | 按原始候选或补救候选分层，以及相同观测前缀下不同未来外力的净空差 |
| margins.csv、admission.csv.gz | 规划裕量的独立检验及逐任务离线选择。covered 为该图所有指定场景均满足损失上界的地图数 |
| audit.json | 三批回放误差、独立复核的轨迹数量和模型校验值 |
