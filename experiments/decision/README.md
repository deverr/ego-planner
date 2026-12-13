# 观测截止时刻与四旋翼穿门净空

[读结果与推导](Findings.md) · [相关工作与下一轮关键实验](Positioning.md) · [试验协议](protocol.md) · [结果图](results/overview.png)

这是用户复现的浙江大学 FAST Lab [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) 上的独立研究实验。原有的地图、A* 和 B 样条优化等代码归原作者。实验复用仓库的 [EGO 接口](../online/bridge.cpp)、[候选几何筛选](../retime/candidates.h)、[扰动观测器](../disturbance/observer.h)、SO(3) 控制及四旋翼动力学。本目录增加延后分叉、匹配未来、时间截断、损失预测、在线选路和信息限制分析。没有更改默认 ROS launch。

## 仅用随附记录复算

进入本目录，使用 Python 3.12。快速核算只需要标准库，完整分析另需 requirements.txt 中的版本。图中文字使用 Noto Sans CJK JP。verify.sh 会重建本目录 results 下的模型与统计结果，若要保留原样可在副本运行。

```bash
python3 recount.py
python3 -m pip install -r requirements.txt
bash verify.sh
```

- 原始表为 maps、routes、observations、flights 与 delays。距离按米，时间戳和队列按毫秒，参考曲线 time 按秒。每个 seed 对应一张独立地图。profile 与 event 构成重复条件，action 是候选编号，side 为柱编号。
- 无前缀是训练、主测试与外推。third_ 表示三情形新图，dense_ 表示在相同三情形地图上增加动作。models.json 是上一轮冻结基线。coefficients.json 与 forest.json 用于 1450 ms 在线评分。live 是实际在仿真循环内选路产生的记录。
- summary.csv 是每项策略的计数及净空。contrasts.csv 为前项减基线的配对区间。worst_mm 只有 event=all 才代表组内最坏。frontier.csv 按两类先验分别报告组数，bound_hits_at_zero 始终指零阈值。tax.csv.gz 保存逐组全知和共同选路结果。decomposition.csv 分解信息来源，swaps.csv 是组内随机重配的精确期望。sensitivity.csv 核对候选密度与补救路径的影响。

## 从源码重跑

完整代码包包含同仓库的依赖。Linux Debian 13 amd64，准备带 trixie 索引的 apt、g++、make、Python 和所列 Python 包。导航脚本在本地构建目录下载展开 ROS 1 组件，依赖可访问软件源，避免并发运行多个构建。每次 collect.sh 需使用未占用的输出目录。两个子进程各使用一个本地 ROS master。先保留随附冻结模型 results/models.json 和依赖目录中的预训练基线。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
bash ../navigation/build_debian.sh
python3 queues.py
bash build.sh
bash collect.sh build/new 5001 5480
python3 dataset.py build/new
python3 model.py
bash build.sh live
LIVE=1 bash collect.sh build/newlive 5181 5480
python3 audit.py build/newlive
bash collect.sh build/newthird 5601 5760
python3 third.py build/newthird
bash build.sh forest
LIVE=tree bash collect.sh build/newtree 5601 5760
python3 audit.py --third build/newtree
bash build.sh dense
LIVE=dense bash collect.sh build/newdense 5601 5760
python3 sensitivity.py build/newdense
bash verify.sh
```

C++ 中的 A* 墙钟超时、系统负载、编译器与标准库可能改变候选生成或计时。脚本检查重复运行的地图、动作和结果。若跨机器不一致，应先定位差异，不能悄悄丢弃不一致地图。重新计算统计不需要 ROS。
