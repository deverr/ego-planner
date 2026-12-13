# 时延里程计的在线预测与残差补偿实验

> 后续已完成 [ROS 1 障碍导航试验](../navigation/Findings.md)。以下内容记录早期无障碍仿真与回放阶段，结论以对应实验条件为限。

基于 [deverr/ego-planner 45574fb](https://github.com/deverr/ego-planner/tree/45574fb507448cc2fbee3bb4aef84f24389359a4)，上游为[浙大 FAST Lab 的 EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner)。规划器、B 样条、动力学、SO(3) 控制及原实验框架归原作者。本分支增加时延预测、时间对齐残差、分路注入与可重复的数值对照。仅用于仿真研究。论文需按实际分工、来源、软件许可证和会议规则披露贡献。

## 复现

在当前目录运行。所需工具为 Linux、g++、make、Eigen 3、Boost 开发头文件、curl、Python 3、NumPy 和 pandas。这里使用 g++ 14、Eigen 3.4 和 Boost 1.83。首次下载约 44 MiB。不同标准库的随机数序列可能略有不同。

```bash
# 对已附 CSV 复算统计，无需 ROS 或下载数据
python3 summarize.py
# 编译、单元测试、下载与校验数据、跑全部实验
./reproduce.sh
# 只试跑一条轨迹的全部对照
make -j2 all check
build/closed_loop 401 401 lowpass > build/example.csv
```

完整复现写入 build/reproduction，保留随仓库附带的 results。头文件不在系统目录时可用 `HEADERS=/tmp/header-deps/usr/include ./reproduce.sh`，该路径是本次工作区临时目录。make 从工程原文件提取电机混控，移除三个数值源文件未使用的 ROS include，在 build 目录编译。linear_loop 只在临时副本中移除原 SO3Control 中 ka 引入的额外加速度误差项，仍保留其余非线性和动力学。

## 方法及边界

1. [age_predictor.h](../../src/uav_simulator/so3_control/include/so3_control/age_predictor.h) 在收到里程计时，按源时间计算 5、20、50、100、160 ms 五个窗口的速度差商，形成 3×5 矩阵 X。三个空间维度共用一组系数。历史缺失时该列为零。只对已到达的标签做在线学习。
2. 每个预测时长 h（10、25、50、80、120 ms）独立拟合未来平均加速度。收到时间戳 s 的状态后，寻找历史时间 t 使 s−t 接近 h（容差 3 ms），以 (v_s−v_t)/(s−t) 为标签，以历史 X_t 为输入。按 2 s 时间常数遗忘，求解带 25I 正则的最小二乘。将加速度模限制在 15 m/s²。single 仅用 50 ms 模型，multi 对各预测速度增量线性插值，并积分回到位置。
3. 实际外推时长为控制调用时间减去最新源时间戳。重复、倒序、非有限样本不进入训练。间隔超过 200 ms 重置，外推超过 120 ms 回退为原观测。这里假设时钟同步、速度在世界坐标系、输入约 200 Hz。低频或时间戳不准时模型可能缺训练对。
4. [age_residual.h](../../src/uav_simulator/so3_control/include/so3_control/age_residual.h) 以里程计源时间为终点，在最近约 100 ms 上积分之前的名义外环加速度指令（含反馈及先前补偿），减去同一时间段的实测速度变化，再除以窗口时长。对所得差值限幅 2.5 m/s²、乘 0.7。+res 直接使用，+lp 加入时间常数 80 ms 的一阶低通。通过等效速度目标偏置送入已有控制器。+shift 是消融，将指令积分窗口整体移到到达时间。这里的名义输入是外环近似，未精确包含内环、空气阻力和原 ka 项，补偿也可能修正模型偏差。
5. 对照为旧观测 raw、恒速 cv、四种速度差分窗口的恒加速度 ca5/20/50/100、速度和加速度二状态白噪声 jerk 卡尔曼滤波 kf1/10/100（q=1/10/100，速度观测标准差 0.02 m/s），以及 single。所有方法都在同一延迟信息集上运行，滤波器的位置以最新观测为锚点。KF 参数只覆盖小网格，不能代表所有现有估计器。

## 数据及指标

- replay.csv 来自 [VINS-Mono 所收录的 EuRoC 参考轨迹](https://github.com/HKUST-Aerial-Robotics/VINS-Mono/tree/90dabb5ec79946ae42fd2e1e91d4e69aabe1e25d/benchmark_publisher/config)，固定版本和 SHA-256 见 fetch.sh 与 euroc.sha256。11 条参考状态序列人工施加延迟，以延迟后的参考状态作为输入，当前参考状态只作评分。参考数据可能经过离线平滑，不等同在线 VIO、实机控制或真实链路延迟。各序列独立初始化，前 2 秒不计分。
- closed_loop.cpp 运行无障碍合成三次 B 样条、固定航向、1 kHz 动力学、200 Hz 里程计及控制、100 Hz 轨迹命令。每次 14 秒，后 12 秒共 2400 个评分点。含零噪声和独立高斯噪声两档（每轴位置 2 mm、速度 0.02 m/s）。每个种子固定路径、时延和噪声流。未运行完整的 EGO 地图搜索、在线重规划、避障或 ROS 回调调度。failure 仅表示计分段位置误差超过 2 m 或触地。
- zero 为零延迟检查，fixed20/50 固定请求 20/50 ms，fifo20 请求 20±20 ms，fifo50 请求 50±25 ms。抖动均匀采样并保序，除 zero 外按 2 ms 定时器向上取整。在 200 Hz 使用端取样后固定组平均年龄为 22.5、52.5 ms。以 profiles.csv 实际年龄为准，不能将 fifo 与 fixed 解释为同均值实验。
- pos_rmse_m 和 vel_rmse_mps 评价估计状态对当前真值，track_rmse_m 评价实际位置对连续参考，drift_rmse_m 评价实际位置对同噪声无延迟原控制器轨迹，delta_force_rms_N 为相邻控制输出力向量差的均方根。该指标仅反映命令波动，不是能耗。
- 每条轨迹先求 RMSE，再等权平均四个非零延迟配置、仿真两档噪声及各轨迹。paired.csv 中正值表示候选误差更低。以序列或随机种子为配对单位做 20,000 次百分位 bootstrap，固定随机种子。区间反映已选场景的抽样变动，未校正多重比较，也未覆盖模型选择或仿真到现实的系统误差。开发、验证与后续追加实验见 [protocol.md](protocol.md)。

## ROS 1 接入

原有工作空间重新编译后，默认 age_compensation 为 off，保留原路径。示例仅针对仓库仿真。此前批量脚本不会自动区分补偿方式，禁止将不同方法的同 ID 数据写进同一个 summary.csv。

```bash
roslaunch ego_planner_experiments exp.launch control_only:=true age_compensation:=multi+lp odom_delay_ms:=50 odom_jitter_ms:=25 jitter_seed:=401
rostopic echo /so3_control/input_age_ms
```

分别换成 raw、cv、ca20、kf10、kf10+lp、multi、multi+lp 做对照。+res、+shift 只在离线试验暴露。control_only 为 true 时规划和点云渲染取原始状态，SO(3) 控制器收到延迟状态。消息原时间戳不改。固定 jitter_seed 只控制随机序列，无法固定 ROS 调度。ros_smoke.cpp 使用 ROS master 在同一进程中实例化 nodelet，发布恒速合成消息并检查输出。完整 ROS 导航和真机尚未验证。

## 追加实验和资料

- results/align.csv 和 linear.csv 对应 501–524，比较积分窗口终点为采样时刻（+lp）与到达时刻（+shift），后者完全忽略了时延。两种模式都用源时间戳做状态外推。linear 只表示去掉额外 ka 项，并非线性动力学。
- results/timing.csv 的种子 601–624 使用更强对照。+nom 从到达时刻减去名义延迟，+mean 减去独立 50 s 序列标定的平均转发延迟。校准采用相同的到达分布和新随机种子，校准对象是转发时延，不是控制器取样年龄。switch 每 500 ms 在 10 与 80 ms 间切换，带 ±5 ms 均匀抖动，名义值取 45 ms。各方案只改变历史指令的积分窗口，速度差仍取同一对测量。未比较对原论文的完整复现。
- 运行 `python3 plot_results.py` 需要 matplotlib。各阶段结果使用不同的种子，不能直接相减并作因果解释。表中 RMSE 统一为三维欧氏误差的时间均方根。
- 本次临时环境的 ROS 1 单节点检查使用 Debian ROS 1、gencpp 生成的 quadrotor_msgs 和 ros_smoke.cpp。编译时需加 so3_control/src、so3_control/include、Eigen、catkin 的 include 路径，链接 SO3Control 与 nodelet、roscpp、pluginlib 等库。在隔离的本地 master 下，运行该测试程序（不传参数为 multi，传 multi 或 kf10 测对应的 +lp 版本）。此检查覆盖消息投递、预测与控制输出，不替代 catkin 全工程部署。

### 相关工作

[Dao 等，Actuator-Aware Observer Inputs for Cascade ADRC of Quadrotors](https://arxiv.org/abs/2610.39126) 已研究带延迟观测与执行器输入对齐及噪声影响，并提供[代码](https://github.com/Quang61123/actuator-aware-cascade-adrc)。时间对齐本身已有先例。本实验研究外环的有限时间窗积分残差与在线多时长速度预测。尚未证明这些组合有文献首创性，也未与该论文的完整 ADRC、[PACED-5G](https://arxiv.org/abs/2301.13097) 或[时延补偿 NMPC](https://arxiv.org/abs/2010.11264) 做直接对比。
