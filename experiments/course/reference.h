#pragma once
#include "../online/bridge.h"
#include <vector>
struct PVA { Vec p,v,a; };
struct Reference {
  double cost=0,seconds=0;
  std::vector<PVA> samples;
};
bool gcPlan(double speed,const Gate& g,int mode, Reference& ref);
