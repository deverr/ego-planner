# 规划与反馈两条里程计链路的时延实验

[研究报告](Findings.md) · [试验方案](protocol.md) · [结果图](results/overview.png) · [上一轮观测截止实验](../decision/README.md)

本目录基于用户复现的 [ZJU FAST Lab EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner)。沿用其地图、搜索与 B 样条优化，复用本仓库的仿真器、SO(3) 控制、KF10、双窗补偿及上一轮延后分叉的候选路线。本轮独立增加规划和控制消息队列、跟踪误差几何分解、选路后校准及预测时限对照。所有修改限于研究仿真，默认 ROS 运行配置保持原样。

## 用已有记录复算

在本目录执行。标准库脚本独立核算 75 组规划策略及 12 组反馈策略。完整脚本会在 results 中重建模型评分、决策与统计表。复算环境使用 Python 3.12，以及 Noto Sans CJK JP 字体。

```bash
python3 recount.py
python3 -m pip install -r requirements.txt
bash verify.sh
```

## 用完整代码包重新积分

沿用上一轮 Debian 13 amd64 本地 ROS 1 依赖，需有可用的 apt trixie 索引、软件源、g++、make 与 Python。已完成导航构建的环境可略过第一步。每次 collect.sh 的目标目录必须是新路径。使用两个独立本地 ROS master，编译器版本和 A* 墙钟超时会影响部分机器的重跑。脚本检查固定路线与主实验结果的一致性。

```bash
bash ../navigation/build_debian.sh
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 queues.py
bash build.sh
bash collect.sh build/main 6001 6400
python3 data.py build/main
python3 policies.py
bash build.sh horizon
HORIZON=1 bash collect.sh build/check 6221 6400
python3 horizon.py build/check
bash build.sh ramp
HORIZON=ramp bash collect.sh build/ramp 6501 6620
python3 ramp.py build/ramp
bash verify.sh
```

## 数据约定

- delays.csv 保存每张地图的 800 个基础到达时刻。控制和规划的附加时延 C 和 P 均从源时间 600 ms 起生效。奇数为慢变，偶数为突发。时延、年龄、过门时间及实际最近时刻的单位为毫秒。routes 中的参考最近时刻 time 用秒。
- maps、routes、samples、inputs 记录地图、候选、各分支闭环结果与可见输入。seed 为地图，event 为扰动未来，action 为路线，side 为门柱。原始距离与误差用米，sqerr 用平方米。g_at_min 是在真实最近时刻的参考距离，normal 为该时刻朝柱子的跟踪偏差。
- scores 和 choices 保存校准及测试图的候选评分和选择。派生距离统一为毫米。summary、contrasts、reroutes 是全任务统计、地图配对区间与改选明细。hit_pp 用百分点，toward 为朝柱误差，time_shift、side_shift 与 tangent 为报告公式中的三项修正。
- coverage 的 C=P=−1 是 15 组条件的合并读数。raw、local、joint 分别为原预测、逐组合校准与联合校准。maps_covered 要求该地图行内涉及的所有未来和条件都满足下界。合并 local 行不具有联合名义覆盖承诺。仅在固定配置已知时使用 local，联合门槛无需知道两路附加延迟或队列类型。
- horizon 为固定路线的额外积分，horizon_summary 和 horizon_by_profile 分别为配对汇总和队列分层，exposure 统计消息年龄超过 120 ms 的时长。与主试验重合的原控制重跑只用于校验。
- ramp_ 前缀是 120 张新地图的独立确认。仅此批次采用渐增时延，在源时间 600–1100 ms 从零增加到指定档位。ramp_summary 同时列出新方法和指定对照的配对差值。同一方案在不同对照行重复出现，不能将这些行的样本量相加。
- control_contrasts.csv 给出各预测器从零附加时延到 50、100 ms 的配对变化及二重差分。loss_tail.csv 是在每张图六种扰动中取最大侵蚀后计算的描述性分位数。独立标准库脚本也核算渐增时延的 12 组控制条件。
