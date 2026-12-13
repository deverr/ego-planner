// Optional outer-loop disturbance estimate for simulation only.
#pragma once
#include <so3_control/age_predictor.h>
namespace odom_age {
class Residual {
  struct Entry { double t; V a; V integral; };
  std::deque<Entry> u_;
  std::deque<State> measured_;
  V correction_=V::Zero();
  bool smooth_;
  bool integral(double t,V& z) const {
    if(u_.empty() || t<u_.front().t || t>u_.back().t+.02) return false;
    auto i=std::upper_bound(u_.begin(),u_.end(),t,
        [](double x,const Entry& e){return x<e.t;});
    --i;
    z=i->integral+(t-i->t)*i->a;
    return true;
  }
 public:
  explicit Residual(bool smooth=false):smooth_(smooth) {}
  // u is the nominal outer-loop acceleration including previous correction.
  // Zero-order hold between actual command times, no future input assumed.
  void record(double t,const V& u) {
    if(!u.allFinite() || !std::isfinite(t)) return;
    if(!u_.empty() && (t<u_.back().t || t-u_.back().t>.1)) reset();
    V z=V::Zero();
    if(!u_.empty()) z=u_.back().integral+(t-u_.back().t)*u_.back().a;
    u_.push_back({t,u,z});
    while (u_.size()>512 || t-u_.front().t>.5) u_.pop_front();
  }
  void reset() { u_.clear(); measured_.clear(); correction_.setZero(); }
  // offset is zero in the proposed method. For the offline ablation only,
  // shift both limits together to end the command window at arrival.
  void observe(const State& s,double offset=0) {
    if(!measured_.empty() && s.t<=measured_.back().t) return;
    const double step=measured_.empty()? 0 : s.t-measured_.back().t;
    measured_.push_back(s);
    while(measured_.size()>1 && measured_[1].t<=s.t-.10+1e-6)
      measured_.pop_front();
    const auto& a=measured_.front();
    double dt=s.t-a.t;
    V z0,z1;
    if (dt<.099 || dt>.125 || !integral(a.t+offset,z0) || !integral(s.t+offset,z1)) {
      correction_.setZero();
      return;
    }
    V discrepancy=(z1-z0-(s.v-a.v))/dt;
    const V desired=.7*discrepancy/std::max(1.,discrepancy.norm()/2.5);
    const double alpha=smooth_ ? -std::expm1(-step/.08) : 1.;
    correction_+=alpha*(desired-correction_);
  }
  V correction(double t) const {
    if(measured_.empty() || t<measured_.back().t || t-measured_.back().t>.1200001)
      return V::Zero();
    return correction_;
  }
};
} // namespace odom_age
