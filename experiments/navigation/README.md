# ROS 1 障碍导航与里程计数据时延

基于[用户复现仓库](https://github.com/deverr/ego-planner)的 45574fb 和 [ZJU FAST Lab EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner)。原规划器、仿真地图、动力学和控制器均沿用已有工作。这里新增的是里程计预测与残差实验、闭环编排、测时和独立评分。仅用于仿真研究。

- [试验结果及解释](Findings.md)　[真机设备和验证顺序](Hardware.md)
- [逐轮导航数据](results/navigation.csv)　[冻结输入回放](results/prediction.csv)　[首张地图的三组时间序列](results/traces.png)

## 实际运行链路

读取 experiments/launch/exp.launch 及其 include，使用单独的 ROS master，运行 mockamap、CPU 点云感知、点云转发、栅格建图、EGO 全局路径与在线重规划、B 样条轨迹服务器、里程计转发、SO(3) 控制器及四旋翼动力学。预设航点模式不需手动触发，跳过交互航点与可视化节点。standalone.cpp 在独立进程直接载入同一控制器 nodelet。使用真实 ROS 1 消息、墙钟和回调。没有启动 RViz、GPU 深度渲染、视觉里程计、飞控或接触物理。

地图为 40×40×3 m 的 Perlin 点云，体素 0.1 m，fill 为 0.12，复杂度 0.05，种子 1、2，点云感知半径 5 m。CPU 版按视场筛点，未模拟遮挡射线。起点为 (−18,0,0)，航点依次为 (−15,0,1)、(0,15,1)、(15,0,1)、(0,−15,1)、(−15,0,1)。设定规划速度上限 4 m/s、加速度 3 m/s²。动力学名义 1 kHz、里程计 200 Hz、位置指令 100 Hz。真实墙钟可能因调度偏离名义周期。

control_only 为 true，渲染和规划收到原始仿真状态，只有控制器使用延迟里程计。注入均匀取样的 50±25 ms，保序队列和 2 ms 定时器会改变分布。按地图使用 401、402 两个抖动种子。另在地图 1 做两轮零附加延迟检查。没有替换源时间戳。每组独立在线重规划，随机种子无法固定系统调度、指令或完整机器人路径。

## 评分口径

- status 是在线结束条件。启动位置指令 10 秒后，真值离目标小于 0.5 m、速度小于 0.3 m/s，且位置指令离终点小于 0.1 m，连续约 1 s 则为 settled。首轮上限 90 s，此后 65 s。超时保留。
- gates 检查真值依序进入各航点的 2 m 球。strict 要求 gates 及 settled。arrived 是发现指令末端偏差后增加的辅助指标，检查 gates 和最后约 0.95 s 的真值位置、速度，取消对末条指令的要求。两种口径分别列出。
- rmse_cm 使用每个位置指令的源时间戳对仿真真值线性插值，计算三维位置跟踪误差均方根。取首条命令到最后一条速度模大于 0.0001 m/s 的命令，避免超时使尾部悬停稀释误差。中途停顿保留，未完赛的误差只反映实际飞过的路段。p95_cm 为误差的第 95 百分位。
- min_cm 和 ref_min_cm 分别计算运动窗口内真值折线及指令折线到完整地图点集的最小三维距离，按线段查找最近点。below20_s 以左端采样近似统计低于或等于 20 cm 的累计秒数。pass20 要求 arrived、非空点云和最小距离超过 20 cm。20 cm 是假定球半径，未考虑地面、实机外形、姿态、地图量化或物体表面。每个点的距离均为中心距。仿真没有接触力，不能据此报告真实碰撞率。
- age50_ms 和 age95_ms 取控制器内部使用时刻减最近源状态时刻。超过 120 ms 时当前预测器回退到原始观测。relay.csv 是额外记录器收到消息和源时间的对应表，其传输和排队延迟可能与控制器不同。prediction.csv 固定每条记录器到达序列，在真值时间点只使用已经收到的观测，对所有预测器回放相同的源状态，不重新仿真，也不评估残差控制。missing_source 记录无法与真值时间戳配对的消息数。
- 每次飞行日志有 truth、command、age、cloud 和 relay 五个 CSV、meta.json 和各节点非空日志。发布包按 SHA-256 合并相同 map.csv，保留 map.sha256。轨迹指令记录位置、速度及轨迹 ID，未记录完整姿态、加速度指令和电机输出。不能只凭日志逐帧重建控制力。

## 从数据包复算

将 EGO-Navigation-Logs.zip 解压到项目旁边，目录为 records。以下命令从项目根目录运行，计分使用 Python 3.9+、NumPy、SciPy，制图另需 matplotlib。C++ 回放需要 g++、Eigen 3，无需安装 ROS。图像保存到 experiments/navigation/results/traces.png。

```bash
N=experiments/navigation
python3 "$N/test_score.py"
python3 "$N/score.py" ../records > navigation-check.csv
g++ -std=c++14 -O2 -Isrc/uav_simulator/so3_control/include -I/usr/include/eigen3 \
    "$N/relay_replay.cpp" -o relay_replay
./relay_replay ../records/s* > prediction-check.csv
python3 "$N/plot.py" ../records
```

## 重新执行完整导航实验

仅在隔离的仿真机使用。Debian 13 amd64 上需要可用的 trixie apt 索引、g++、make、Python 3，编译目录和下载缓存保存在项目内。脚本下载并解包运行依赖及选定头文件，不做系统安装。建议留出至少 3 GB 空间及 8 GB 内存。首次加载命令的工作目录为项目根目录。

```bash
N=experiments/navigation
bash "$N/build_debian.sh"
# 单轮
(
  source "$N/build/setup"
  python3 "$N/run.py" trial --bin "$N/build/bin" --seed 1 --mode kf10 \
    --delay 50 --jitter 25 --jseed 401 --speed 4 --timeout 65
)
# 用新目录串行执行全部 14 轮
bash "$N/run_matrix.sh" runs
python3 "$N/score.py" runs > navigation-new.csv
```

若已有兼容 ROS 1 的 catkin 工作空间，可编译并加载工作空间环境，确保能找到 ego_planner_experiments 和自定义消息，在没有本地 build/setup 时省略 --bin 参数。该分支使用常规 nodelet 可执行程序，本次未在该分支做完整实测。不要连接任何真机话题。

本次在 Debian 13 云端采用分批下载依赖、自定义头文件路径和直接链接，未使用 Docker 镜像。build_debian.sh 整合了该过程，已用缓存依赖重新生成消息、编译和检查全部 6 个 C++ 可执行文件。未在全新机器上测试一键下载。编译参数 -include deque 补齐 mockamap 隐式依赖，-Wno-narrowing 兼容原优化器头文件中超出 int 范围的默认值。未使用该备用梯度下降实现，实际运行保留 EGO 的 B 样条优化路径。头文件转换警告及上游多项式轨迹函数的返回值警告仍在，复用前应审核。

首次十轮和追加四轮分两个会话执行。独立进程逐轮运行，宿主机调度、并行编译或离线统计会影响时延。复跑只期望复现配置及评分规则。若系统负载高，建议在独占 CPU 时重复整个批次，交错算法顺序，并同步记录传感、规划和控制调用时间。

对本次两地图数据做一致性检查可执行 `python3 experiments/navigation/check_results.py`。该命令检查 14 轮记录、同种子地图的一致性、点云和轨迹消息、154 组回放的样本配对，并输出按轨迹等权统计。要从已发布的 navigation.csv 重画全组对照图，执行 `python3 experiments/navigation/compare.py`。
