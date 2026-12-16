#pragma once
// Physics rollout with an explicit disturbance-switching prior.
//
// The persistence rollout (model.h) assumes the current lateral force stays.
// Here the future force is a mixture of scenarios whose weights come from a
// prior estimated on the training maps only (prior.py -> build/prior.inc):
// the event frequencies, the empirical switch times and the force magnitude.
// The planner still reads only the delivered-odometry snapshot.
//
// Posterior over scenarios given the current correction F and the delivered
// stamp: a switch is assumed already absorbed by the observer if it happened
// before stamp - lag_ms. Let P = fraction of training switch times <= that
// cutoff. With |F| >= force_on ("on" state):
//   keep F      : p_steady + (p_flip + p_onset + p_other) * P   (no further change)
//   flip -> -F  : p_flip * (1 - P), switch time from training times > cutoff
//   stop -> 0   : p_stop * (1 - P)
// With |F| < force_on ("off" state):
//   keep F      : p_quiet + p_stop * P
//   onset/other -> +/-force_mean : (p_onset + p_other) * (1 - P), split by sign
// Switch times in the future branch use `points` quantiles of the remaining
// training switch times. Weights are normalised.
#include <vector>
#include <algorithm>
#include <cmath>

namespace prior {
#include "prior.inc"

struct Scenario { double weight; bool change; model::Switch sw; };

// detect: if the correction moved by more than force_on within the last
// 300 ms, a switch is taken as already observed, so no further change is
// expected (one switch per flight in the training design).
inline std::vector<Scenario> scenarios(const model::Snapshot& s,bool detect=false,
                                       double lag_ms=100.,int points=5){
  const double stamp_ms=s.filter->stamp()*1000.;
  const double cutoff=stamp_ms-lag_ms;
  const int n=sizeof(switch_ms)/sizeof(int);
  std::vector<int> future;
  for(int t:switch_ms)if(t>cutoff)future.push_back(t);
  const double P=1.-double(future.size())/n;
  std::vector<Scenario> out;
  const double F=s.correction;
  if(detect&&std::isfinite(s.correction_past)&&std::abs(F-s.correction_past)>force_on){
    out.push_back({1.,false,{0,F}});
    return out;
  }
  const bool on=std::abs(F)>=force_on;
  double keep=on?p_steady+(p_flip+p_onset+p_other)*P:p_quiet+p_stop*P;
  out.push_back({keep,false,{0,F}});
  if(!future.empty()){
    std::vector<std::pair<double,double>> after;   // (probability, force after)
    if(on){after={{p_flip,-F},{p_stop,0.}};}
    else{const double h=.5*(p_onset+p_other);after={{h,force_mean},{h,-force_mean}};}
    for(int k=0;k<points;++k){
      // Mid-quantile of the remaining switch times; never earlier than now.
      const int idx=std::min<int>(future.size()-1,int((2*k+1)*future.size()/(2.*points)));
      const int at=std::max(future[idx],s.now_ms);
      for(auto& a:after)out.push_back({a.first*(1.-P)/points,true,{at,a.second}});
    }
  }
  double total=0;for(auto& c:out)total+=c.weight;
  for(auto& c:out)c.weight/=total;
  return out;
}

struct Expected { double bias_mm=0,min_mm=0; int rollouts=0; };

inline Expected expect(const model::Snapshot& s,const Points& path,const Gate& g,
                       const std::vector<Scenario>& sc){
  Expected e;
  for(const auto& c:sc){
    const auto p=model::rollout(s,path,g,c.change?&c.sw:nullptr);
    e.bias_mm+=c.weight*p.bias_mm();
    e.min_mm+=c.weight*p.min_mm();
    ++e.rollouts;
  }
  return e;
}

// Grid search maximising the expected minimum clearance over the scenarios.
inline double search(const model::Snapshot& s,Points& path,const Gate& g,int stage,
                     Expected* chosen=nullptr,int grid=13,bool detect=false){
  const auto sc=scenarios(s,detect);
  const double cap=stage?100.:90.;
  double best=-1e18,move=0;
  Expected keep;
  for(int i=0;i<grid;++i){
    const double mm=-cap+2.*cap*i/(grid-1);
    Points cand=recenter::shifted(path,g,stage,mm);
    if(std::abs(mm)>1e-9&&!valid(cand,g))continue;
    const auto e=expect(s,std::abs(mm)>1e-9?cand:path,g,sc);
    if(e.min_mm>best+1e-6||(std::abs(e.min_mm-best)<=1e-6&&std::abs(mm)<std::abs(move))){
      best=e.min_mm;move=mm;keep=e;
    }
  }
  if(std::abs(move)>1e-9)path=recenter::shifted(path,g,stage,move);
  if(chosen)*chosen=keep;
  return move;
}

}  // namespace prior
