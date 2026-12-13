#pragma once
#include <so3_control/age_predictor.h>
#include <so3_control/age_residual.h>
#include <iostream>
#include <iomanip>
#include <random>
#include <numeric>
using namespace odom_age;
const std::vector<std::string> methods={"raw","cv","ca5","ca20","ca50","ca100","kf1","kf10","kf100","single","multi"};
struct Schedule {
  std::string name;
  int base, jitter;
};
const std::vector<Schedule> schedules={{"zero",0,0},{"fixed20",20,0},{"fixed50",50,0},
                                     {"fifo20",20,20},{"fifo50",50,25}};
struct Channel {
  std::mt19937 rng;
  Schedule plan;
  int last=-1;
  std::deque<std::pair<int,State>> pending;
  Channel(int seed, Schedule schedule) : rng(seed), plan(schedule) {}
  void push(int ms, const State& s) {
    // Ideal 2ms timer, order-preserving queue, as in the delay relay.
    if (!plan.base && !plan.jitter) last=ms;
    else {
      double requested=plan.base+std::uniform_real_distribution<double>(-plan.jitter,plan.jitter)(rng);
      if(plan.name=="switch") requested+=(ms/500)%2 ? 35 : -35;
      last=std::max(last,2*int(std::ceil((ms+requested)*.5)));
    }
    pending.emplace_back(last,s);
  }
  void deliver(int ms,Predictor& filter,Residual* residual=nullptr,bool shift=false,double lag=0) {
    while(!pending.empty() && pending.front().first<=ms) {
      if(!filter.observe(pending.front().second)) throw std::runtime_error("invalid sample");
      if(residual) residual->observe(pending.front().second,shift ? ms*.001-pending.front().second.t-lag : 0.);
      pending.pop_front();
    }
  }
};
struct Errors {
  double sum2=0;
  std::vector<double> values;
  void add(double x) {
    if (!std::isfinite(x)) throw std::runtime_error("nonfinite metric");
    sum2+=x*x;
    values.push_back(x);
  }
  double rms() const { return std::sqrt(sum2/values.size()); }
  double mean() const {return std::accumulate(values.begin(),values.end(),0.)/values.size();}
  double p95() {
    auto m=values.begin()+size_t(.95*values.size());
    std::nth_element(values.begin(),m,values.end()); return *m;
  }
};

// Mean age at the relay output, independently calibrated without plant data.
inline double calibratedLag(Schedule plan) {
  Channel ch(93814,plan);
  double sum=0;
  for(int i=0;i<10000;++i) {
    ch.push(5*i,{.005*i,V::Zero(),V::Zero()});
    sum+=ch.last-5*i;
    ch.pending.clear();
  }
  return .001*sum/10000;
}
