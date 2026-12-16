# ego-v1：时延反馈下的窄门穿越实验（报告与结果摘要）

全部为闭环数值仿真。阅读顺序：

1. `SUMMARY.md`：总汇总，说明哪些结论站得住。
2. `FOLLOWUP.md`：每个世界 30 条序列、过门后测量误差、三维 M 感知竖直修正。
3. `arbiter/ARBITER.md`：在线仲裁，即学习修正与物理推演的在线加权。
4. `model-rule/RESULTS.md`（二维）、`gate3d/RESULTS3D.md`（三维）：各轮对照实验。
5. `V1.md`（时间修正的理论上限）、`E1.md`（预测目标与信息来源）。

**代码位置**：报告中提到的 `model-rule/experiments/recenter/` 就是本仓库的 `experiments/recenter/`；`gate3d/experiments/gate3d/` 就是 `experiments/gate3d/`。报告里提到的补丁 `model-rule.patch` 和 `gate3d/gate3d.patch` 的内容，已经直接提交在这个分支上。

**没有提交的文件**：
- 大于 1 MB 的原始数据：网格表 `arbiter/data/blend*.csv.gz`；逐次飞行的 `*_runs.csv`；`sequences.tgz`；各条件的原始飞行 `*.csv.gz`。
- 这些都可以用 `experiments/` 下的脚本重新生成。仿真是确定性的，重跑结果逐位一致。
