# 基于模型的前向推演规则：对照组说明

这组规则回答一个问题：**你的学习型预测器，是否比一个不需要任何训练的模型预测器更好？**

模型预测器的做法：在决策时刻，用控制器自己掌握的信息，把名义四旋翼的闭环一路推演到门平面，直接算出两侧净空，不用任何学习模块。

## 新增的规则

| 规则 | 1.45 s | 1.70 s | 对应的学习型规则 |
|---|---|---|---|
| `model` | 用模型推演得到 B̂，再按 a = −B̂ / gain1 修正 | 只记录预测，不修正 | `once` |
| `model_twice` | 同上 | 在已修正的轨迹上再推演一次，按 b = −B̂ / gain2 修正 | `twice` |
| `model_search` | 在同一组横向形状上取 13 个幅值，逐个推演，选预测最小净空最大的那个 | 同样搜索 | 不依赖任何学习量 |

- `model` 和 `model_twice` 与 `once`、`twice` **只在 B̂ 的来源上不同**：修正形状、增益 gain1 和 gain2、可行性收缩和约束检查完全相同。所以它们的差异只反映预测器的差异。
- `model_search` 连学习得到的增益也不用，是完全基于模型的上界对照。
- 同一次运行里还会跑 `center`、`once`、`twice` 作为配对基线。`center` 在两个决策时刻也会运行一次推演，但只记录结果、不修正，用来离线比较预测精度。

## 模型能读到的信息

规则只读取以下信息，与学习型规则的可用信息一致：

- 已送达的里程计：使用控制器所用 KF10 预测器的副本；
- 控制器上一次发出的指令；
- 当前横向扰动补偿量；
- 最近 40 个时刻的消息年龄均值；
- 参考样条和门的几何。

规则不读取真实状态、时延档位 C、扰动事件和慢电机标记。

推演时用的模型：

- 名义电机时间常数；
- 扰动设为恒定，大小等于当前补偿量；
- 时延固定为最近 40 个时刻的消息年龄均值；
- 无测量噪声；
- 已经采样但尚未送达的观测，用预测器自己的估计补齐。

计算期间仿真时钟冻结，这与仓库现有规则的处理一致。每次推演的耗时都记在 `model.csv` 里。

## 文件

- `model-rule.patch`：在仓库根目录执行 `git apply` 即可套用；
- `experiments/recenter/model.h`：推演和搜索的实现；
- `simulate.cpp`：新代码全部包在 `#ifdef MODEL` 里，不改变现有 `online`、`live`、`screen` 构建的行为；
- `build.sh`、`run.py`：新增 `model` 构建目标；
- `model_check.cpp`、`model_check.sh`：不依赖 ROS 的单元检查；
- `model_eval.py`：统计和配对区间。

## 运行步骤（Debian 和 ROS 环境，仓库根目录）

**1. 套用补丁**

```bash
git apply model-rule.patch
```

**2. 先跑不依赖 ROS 的单元检查**

```bash
bash experiments/recenter/model_check.sh
```

检查条件：让真实闭环和推演模型完全一致（扰动恒定且已知、时延恒定、无噪声、名义电机），覆盖 30 张图 × 3 档时延 × 3 种扰动力，共 270 例。每例跑两种推演：

- **从真实状态出发**：用真实的当前状态和真实的待送达样本启动推演。它检验的是代码本身，误差必须小于 0.01 mm，否则命令以非零状态退出。
- **只用控制器已有的信息**：与 `simulate.cpp` 中的用法完全相同。它的误差来自数据陈旧造成的信息损失，只记录，不作为判定条件。

逐例结果写在 `experiments/recenter/build/model_check.csv`。**这一步不通过，就不要跑后面的大实验。**

**2026-12-14 在 macOS（Apple clang，Homebrew 的 Eigen 和 Boost）上的结果**：已通过，退出码为 0。

| 额外时延 | 从真实状态出发：最大误差 | 只用已有信息：平均误差 | 只用已有信息：最大误差 |
|---:|---:|---:|---:|
| 0 ms | 0.000000 mm | 0.12 mm | 0.16 mm |
| 50 ms | 0.000000 mm | 0.12 mm | 0.26 mm |
| 100 ms | 0.000000 mm | 1.01 mm | 1.91 mm |

逐例数据见 `model_check_mac.csv`。另外，`simulate.cpp` 的四种构建（`-DLIVE -DMODEL`、`-DLIVE`、默认、`-DLIVE -DSCREEN`）都通过了 `-fsyntax-only` 编译检查。完整链接需要 ROS 和 EGO 的目标文件，本机没有做。

**3. 编译 model 版本并采集**

在 `experiments/recenter` 目录下运行：

```bash
bash build.sh model
```

```bash
LIVE=model bash collect.sh build/model_test 7217 7936
```

如果还没有 `build/recenter.inc`，先运行 `python3 export_inc.py`。它直接把冻结的 `results/models.json` 导出成 `recenter.inc`，不需要 sklearn，也不会重新拟合模型。不要用 `fit.py`，它会重新拟合并覆盖 `models.json`。`collect.sh` 会把种子分成两半，并行跑两个进程。

**4. 统计**

```bash
python3 model_eval.py build/model_test
```

统计脚本会输出以下内容，写入 `build/model_test/model_eval/`：

1. **复现审计**：`center`、`once`、`twice` 三条规则的净空，应与 `results/test_samples.csv.gz` 逐项一致，因为加入推演不会改变原有飞行；
2. **1.45 s 的预测精度**：在 `center` 飞行上比较模型推演、学习模型和零预测的 RMSE、R²，以及按理想增益修正后的最小净空，并按时延分档；
3. **实际飞行结果**：三条模型规则相对 `center`、`once`、`twice` 的平均最小净空、安全通过率和触碰率之差，按地图做 10,000 次配对 bootstrap；
4. **计算耗时**：每次推演的中位数和第 99 百分位。

## 怎么解读结果

| 结果 | 含义 |
|---|---|
| `model` 接近或超过 `once` | 学习型预测器没有体现出优势。论文贡献要收窄为实验方法和误差分析 |
| `model` 明显不如 `once`，但 `model_search` 接近 `once` | 差距主要在增益和修正形状，不在预测本身 |
| 两者都明显不如 `once` | 学习模型捕捉到了名义模型漏掉的信息，例如慢电机、扰动突变的统计规律或时延的分布。这是你最需要的证据，下一步应拆分出具体是哪部分信息起作用 |

## 已知局限

- 推演把扰动当作恒定值，不知道之后会发生换向。这对模型方法是公平的限制：学习模型同样看不到未来的事件。
- 模型不知道哪些地图用了慢电机（7457–7576），这部分会出现模型失配。
- `model_search` 每个决策时刻要推演 13 次，耗时会比 `once` 高一到两个数量级。
- 推演部分已经在 macOS 上编译并通过检查。整个仿真程序只做过语法级编译，**还没有链接和运行过**，需要在 Debian 和 ROS 环境里完成。
- 生成 `build/recenter.inc` 需要能用的 sklearn（`fit.py` 在文件开头导入了它）。如果只想把已有的 `results/models.json` 导出成 `recenter.inc`，用不到 sklearn。
