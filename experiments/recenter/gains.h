#pragma once
// Position and velocity gains of the lateral SO(3) controller (x, y axes).
// Default values reproduce every published result. The out-of-distribution
// "soft" family changes them in main(); the model rollouts read the same
// values because the planner knows its own controller.
inline double KX=5.7, KV=3.4;
