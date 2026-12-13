# EGO-Planner 时变反馈与最小净空

[研究结果](Findings.md) · [设计记录](protocol.md) · [图表](results/evidence.png)

以用户复现仓库 45574fb 和前面三个仿真实验为基础。使用 [ZJU FAST Lab EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) 的 GridMap、A* 和 B 样条反弹优化器。延迟里程计、动力学和控制源代码在同一仓库。独立结果包可直接从记录重算统计。重新运行仿真需使用完整包。

## 快速验证

在 experiments/feedback 目录中运行，需要 Python 3.10+、NumPy、pandas、matplotlib 和 Noto Sans CJK。audit.py 校验冻结模型、选路和时延。其余脚本更新统计和图表。无需 ROS 或重新下载日志即可从随附的压缩数据重算。

```bash
export OPENBLAS_NUM_THREADS=1
python3 audit.py
python3 analyze.py
python3 paired.py
python3 narrow.py
python3 narrow.py --confirm
python3 plot.py
python3 audit.py
```

## 重新执行动力学

Debian 13 amd64，详见[导航构建说明](../navigation/README.md)。下面第一步仅在缺少导航依赖与目标文件时运行。每个收集脚本会启动两个本地 ROS master，指定的输出目录必须尚不存在。原版搜索的墙钟超时保留，机器负载和浮点库可能影响候选。建议在副本中复现，带参数的分析会更新压缩数据和模型。

```bash
bash ../navigation/build_debian.sh
bash build.sh
bash collect.sh build/main_new
python3 analyze.py build/main_new
python3 paired.py
bash narrow.sh build/narrow_new
python3 narrow.py build/narrow_new
bash confirm.sh build/confirm_new
python3 narrow.py --confirm build/confirm_new
python3 plot.py
python3 audit.py
```

## 数据和实现

- 主批种子 1301–1900，共 9,816 条有效分支飞行。第一批窄门 2001–2200，共 4,164 条。第二批 2301–2500，共 1,312 条。合计 1,000 张地图、15,292 条闭环仿真，不重复计入调试重跑。同图的控制器、时延及候选有配对关系。各批的输出前缀分别为空、narrow_ 和 confirm_。
- maps.csv 保存地图、EGO 求解是否成功、初筛满足要求的曲线数量 initial 和最终有效分支数 branches。seed 同时决定噪声、地图和时延。初始直线速度 2.25–3.20 m/s。用 [上轮选路器](../online/selector.h) 从 EGO 输出与初始曲线之间的 65 条候选中取满足 1 mm 净空及导数约束、控制多边形最短的一条。对控制点 8–10 侧移 0、2.5 或 5 cm，沿远离第一根柱的名义方向，侧移量并非实际净空增量。参考最近时刻须在 1.50–2.50 s，参考速度上限 4.3 m/s，加速度上限 2.8 m/s²。最近点通过粗查及局部三分法计算。
- simulate.cpp 用原 SO(3) 控制器和四旋翼数值模型，积分 1 kHz、里程计和反馈 200 Hz、参考 100 Hz。初始位置和速度与参考一致。噪声标准差分别为 2 mm、0.02 m/s，各轴独立。raw 直接用已送达的最近状态，kf10 用速度和加速度卡尔曼预测，白噪声 jerk 强度取 10，年龄超过 120 ms 退回原始状态。每飞行 4 s，在每毫秒相邻位置间按线段算与竖直柱的最小距离。触碰定义为任一侧净空不大于零。1.25 s 分叉前位置、速度、加速度连续。所有分支前缀的观测和仿真位置已核对。
- delays.csv 为实际执行的保序队列，r0 至 r799 表示每个源样本的释放时刻，单位 ms。slow 为 57 ± 42 ms 的慢正弦漂移叠加小抖动，burst 为 14–28 ms 底噪叠加六个脉冲，注入值截到 158 ms，均向上舍入为 5 ms 整数倍并保序。wind 沿用 slow 加横向恒力，zero 与 d80 为固定 0 和 80 ms。relay、tail 从上轮 8 份普通和 4 份拥塞仿真转发记录截取连续到达减源时间，重新放在等间隔源时钟上。sources.json 保存原始日志哈希。如有先前导航记录，可选运行 `python3 delays.py /path/to/records`，追加 --narrow 或 --confirm 则重建相应批次。随包已包含全部释放时间。
- samples.csv.gz 每个 seed、arm、profile、action 有两条侧柱记录。gap、time、nx、ny、speed 和 ax0…ay4 属于参考曲线。age、mean、recent、frac 为决策时最新年龄、从启动以来有效年龄均值、最近 200 ms 的均值和超过 120 ms 的比例。ex…evy 为最新到达样本减其源时刻参考的位置和速度偏差，mx…mvy 是最近 12 个送达样本的平均偏差。legacy 是上一轮冻结规则以历史均值除以 100 ms 截到 1、FIFO 特征取 0 的近似应用。actual、min_ms、prefix_gap、zmin、rmse、fork_x/y、crosses、inside、err_norm、err_proj 仅用于计分和审计。窄门长尾压力测试中 2130 号图两种控制器在分叉前已从外侧过门，保留这两项任务，不能把这两次过门归因于后续选择。
- models.json 保存变量顺序、训练标准化参数、系数、截距和校准偏移 q。岭回归使用平方残差和加 5 倍权重平方和，分控制器拟合。参考特征为速度、时间、间隙、法向与最近点及之前每隔 0.25 s 的五个加速度投影和逐分量带符号平方投影。加入相应年龄及其交互项，状态模型另加沿法向的位置和速度偏差及其年龄交互项。校准时对每张有候选地图取所有主条件、两侧、分支的最大单侧残差，143 图中取第 137 小，裕量为 max(0, 预测值 + q)。初始分支均已满足数值余量 1 mm，决策按两侧 gap 严格大于要求裕量筛选。
- predictions.csv.gz、choices.csv.gz 保存测试预测和选择。safe、touch、bypass、reject、missing 互斥，触碰优先。oracle 仅为事后实际可过上限。summary.csv、contrasts.csv 报告分时延汇总和地图配对差值。both 合并慢漂及突发。主批差值以 full 减基线，第一批窄门以 rank_full 减基线，第二批以 screen 减基线。正的 safe_pp 代表多通过，负的 touch_pp 代表少触碰。diagnostic.csv 的 any_safe 是事后标签。paired.csv 和 mechanism.csv 只比较同一初始分支与零时延。through.csv 进一步筛选两侧法向 y 分量异号的图。
