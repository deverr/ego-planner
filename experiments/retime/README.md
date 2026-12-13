# 延迟反馈下的穿门轨迹选择和减速

[实验证据](Findings.md) · [本地试验设计](protocol.md) · [上轮研究](../feedback/Findings.md)

在浙江大学 FAST Lab [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) 的复现代码上进行。使用同仓库的栅格、A*、B 样条反弹优化、SO(3) 控制和四旋翼动力学。新增的候选生成、损失估计、排序和验证均位于本目录。代码用于单门仿真，没有改动真实飞控或默认 ROS 导航设置。

## 怎样复现

进入本目录。结果包可只用 Python 3.10+、NumPy、pandas、matplotlib 及 Noto Sans CJK，从保存的全部分支和在线记录重新计算。程序会更新结果文件，建议使用解压副本。为便于重复，限制 BLAS 线程数。

```bash
export OPENBLAS_NUM_THREADS=1
python3 model.py
python3 evaluate.py
python3 rescue.py
python3 audit.py
python3 plot.py
```

重新运行 C++ 仿真需完整研究包，Debian 13 amd64，按[导航构建说明](../navigation/README.md)安装依赖，已有导航构建缓存可略去第一条。每次 collect.sh 启动两个本地 ROS master，输出目录不能重名。权重由训练表生成，测试和补救批次不参与拟合。若机器负载触发上游 A* 墙钟超时，重复运行可能产生不同的图和候选，审计会报错。若系统 python3 没有科学计算软件包，统计命令应使用另装好这些包的解释器。

```bash
bash ../navigation/build_debian.sh
export OPENBLAS_NUM_THREADS=1
python3 queues.py
bash build.sh
bash collect.sh build/new_train 3001 3300
python3 model.py build/new_train
bash collect.sh build/new_test 3301 3600
python3 evaluate.py build/new_test
bash collect.sh build/new_rescue 3701 3900
python3 rescue.py build/new_rescue
bash build.sh live
LIVE=1 bash collect.sh build/new_live 3301 3600
LIVE=1 bash collect.sh build/new_rescue_live 3701 3900
python3 audit.py build/new_live build/new_rescue_live
python3 plot.py
```

## 实现

1. simulate.cpp 在 2.25–3.20 m/s 的初速下构造 5 s 直线。调用 [bridge.cpp](../online/bridge.cpp) 原栅格、搜索与优化器。选择原直线与反弹结果间控制多边形最短的可行曲线，沿用上轮 65 个缩放候选。门内物理宽度为 0.66 m 加 0.025–0.105 m，柱轴位于 x=0，机体为 0.33 m 半径包络。精确几何一直可知。栅格 5 cm 主要用于 EGO 搜索，最终距离由连续圆柱模型计算。
2. candidates.h 检查曲线在 x=0 的交点必须位于两柱之间、每侧最近参考净空至少 1 mm、最近时刻 1.5–2.5 s。参考速度不超过 4.3 m/s、水平前向速度至少 1 m/s、加速度不超过 2.8 m/s²。柱距最小值由粗采样和局部三分近似。编号 0 为原筛选曲线，1、2、3 分别把交点放在可用宽度从第一根柱算起的 50%、18%、82% 位置，4、5、6 对应同样的交点并沿 x 减速。纵向控制点最大后移 0.72 m，过门后恢复进度。横向控制点按固定权重调整，因为 B 样条对控制点线性且 x 不变，给定过门时刻后可以直接解出所需位移。所有修改从第 8 号控制点开始，结点间隔 250 ms。第一处受影响的区间从 1.25 s 开始，拼接点位置、速度、加速度连续。这里只做同一道门内的横向调整，不含从门外绕行的选项。
3. 主实验不做几何补救。补救批次在起飞前若池为空，用门中心线五次平滑侧移的控制多边形构造独立备选，再按相同规则生成和检查。其初始轨迹由解析公式提供，不能把补救分支的表现称为原版 EGO 的表现。
4. 1 kHz 动力学积分，200 Hz 里程计与控制，100 Hz 指令。初始速度与参考匹配，位置及速度观测标准差分别 2 mm 与 0.02 m/s。raw 使用延迟状态，kf10 用速度及加速度卡尔曼预测，观测年龄高于 120 ms 时回退。slow 为 57 ± 42 ms 正弦漂移叠加小抖动，burst 为 14–28 ms 上叠六个 120–440 ms 脉冲，注入值上限 158 ms。按 5 ms 对齐并保持 FIFO。wind 在 slow 上加 y 方向恒力 ±0.22 N，主批次按种子奇偶取符号，补救批次用独立伪随机符号。各臂同图使用相同的噪声和释放时刻。
5. model.py 用训练图两侧有符号净空损失拟合分控制器的岭回归，标准化输入，平方误差和加 5 倍权重平方和。几何输入包括局部速度、最近时刻、参考净空、法向及五点投影加速度。history 加入截至决策时的平均状态年龄。recent 再加最新年龄、最近 200 ms 均值和超 120 ms 比例。history_state 为累计平均及跟踪偏差。full 包含以上全部，偏差由最新和最近 12 个已送达样本在各自源时刻相对参考的位置、速度计算。使用年龄与几何、状态的交互项。模型看不到真实状态、外力、场景标签或未来观测。几何参考可以向前查询。
6. policy.h 在 1.25 s 读取观测，为每条曲线分别估计两柱实际净空，按二者较小值最大化，评分差不超过 1 纳米时视作平手，优先编号小的曲线。simulate.cpp 在 EXECUTE_POLICY 模式下先执行公共前缀，再切换到选中曲线，检查二阶连续性。程序实际闭环执行 4 s，在每毫秒的相邻位置之间计算线段到柱轴的最短水平距离。没有接触力，触碰表示包络距离非正。另一次运行穷举执行每个分支，Python 再次独立选路，audit.py 逐项核对。规划、选路时仿真时钟暂停，实测时间仅含评分选择。未测点云感知、完整 ROS FSM 或飞控网络。

## 输出与统计

- results/train_maps.csv、test_maps.csv、rescue_maps.csv 逐图记录求解和分支数。initial 为第一轮符合条件的候选数。补救批次 primary 为补救前分支数。delays.csv 包含每张图各场景的 800 个释放时间，单位 ms。
- train.csv.gz、test.csv.gz、rescue.csv.gz 每条分支飞行对应两行，每根柱各一行。gap 和 actual 为扣除柱半径及机体包络的最小参考和实际间隙，单位 m。min_ms 为实际最近线段的结束时间。plane_v 为参考过门前向速度。cross_ms 为实际穿过 x=0 的插值时刻。fork_x、fork_y 等真值只用于审计。
- models.json 为本轮训练模型。frozen.json 是上轮的 models.json 原样副本。summary.csv 的 gap 只按最大化最小参考净空选择，geometry 为不使用时延的几何回归，legacy 采用更早一轮包络打分，transfer 为上轮冻结模型在新分布直接应用。no_brake 禁止减速，prefer_brake 优先在减速分支中排序，两者均用本轮完整回归。oracle 和 oracle_fast 用事后真值最大化最小净空，仅作参考。
- side_predictions.csv.gz 和 branches.csv.gz 按柱和分支保存预测。choices.csv.gz 保留每项任务在各策略的选择。budget=0 不拒绝可选任务，10 表示每种场景及控制器各拒绝有候选任务得分最低的 floor(0.1 n) 项，仅作离线比较。不同模型可以拒绝不同任务。safe、touch、bypass、missing、reject 互斥。safe 必须一次从门内正向穿越且两侧实际净空均为正。触碰优先。无候选不算成功，也不能当作一段零净空的飞行。
- contrasts.csv 为完整模型减所列基线，在同图内先平均再按地图重采样 10,000 次。safe 和 touch 以任务为分母，clearance 和 cross_ms 在共同执行的任务上比较。涉及减速的受限候选比较仅使用两类速度均可行的图。errors.csv 中 MAE 为按图等权的两侧损失预测平均绝对误差。both 合并慢漂及突发，wind 单列。未对多重比较校正。稀少触碰的百分位 bootstrap 可能退化，零差异不能证明等效。
- live.csv、live_samples.csv.gz、live_maps.csv 和 audit.json 保存 C++ 在线选择、执行记录和一致性检查。补救批次同类输出使用 rescue_ 前缀。rescue_split.csv 区分原始有候选和启用补救的图。所有数据均为仿真。
