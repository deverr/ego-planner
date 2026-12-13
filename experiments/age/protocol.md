## Validation plan after pilot seeds 101–124

Keep the exact same predictor (2 s forgetting, regularization 25, five forecast horizons), paths and measurement noise distribution. New seeds 201–224 are the held-out simulation set. Compare with raw, CV, CA with four differentiating windows, KF with three jerk intensities, and single-horizon learning. For each seed, average the four nonzero delay profiles and two noise levels equally. Inspect separate noise levels too.

Measure reference tracking RMSE and velocity estimation RMSE as before. Since the pilot showed that accurate state reconstruction does not imply better tracking, also measure pointwise trajectory deviation from the same seed and noise trace with zero added delay, and the RMS force increment per update. These two diagnostics were chosen after the pilot. The zero-delay trajectory is used only for scoring. Count all failures. Bootstrap independent seeds (not timesteps). Treat EuRoC as exploratory delayed reference-state replay. Do not claim better navigation without map experiments.

## Second stage after inspecting 201–224

A separate residual observer scores the average discrepancy between commanded and realized acceleration over the last 100 ms of *source* time. Before looking at any new seeds, fix gain 0.7 and clip the discrepancy norm to 2.5 m/s². Make no claim of optimality. Run all original methods with and without the same observer. Evaluate on a fresh 24 simulated paths, 301–324. Use the original raw zero-delay system as the common drift reference for both groups. Inspect reference tracking and force increments, compare enhanced methods against enhanced baselines too. This cannot test real flight, obstacle avoidance or replan transients.

## Third stage

During the stage-two run, the unfiltered residual visibly increased RMS command increments on the first seeds. Keep that experiment as a negative result for smoothness. Fix a causal first-order low-pass (80 ms time constant, based on source stamps) before evaluating new paths 401–424, all 11 methods with and without the same filtered residual. The candidate is multi+lp. Assess tracking and force increments jointly against each matched control. No cross-stage unpaired comparisons.

## Post hoc mechanism check

Use 501–524 for a matched source-time versus arrival-time integration window. Shift both ends together, retaining all delivered velocity samples and the same window length. Use two predictors (KF10 and multi) and repeat after dropping the upstream nonlinear acceleration-error term in a generated copy. This is a sensitivity check within the same simulator, not an independent navigation stack.

## Stronger time-alignment baselines after finding Dao et al. (arXiv 2610.39126)

Compare source stamps with two baselines that also compensate delay in the command integral. One subtracts the requested delay from receipt, the other subtracts the average realized delivery lag calibrated from an independent 50 s trace of the same profile. Keep the state predictor common, i.e. all arms still use source timestamps for state extrapolation. Evaluate seeds 601–624, fixed and FIFO profiles plus a stress case alternating requested delay between 10 and 80 ms every 500 ms with uniform ±5 ms jitter. Report profiles separately, including cases with no advantage. These local controls do not implement cascade ADRC.
