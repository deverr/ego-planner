#pragma once
// Model-based forward prediction of the two post clearances (no learning).
//
// At a decision instant the planner knows only what the onboard stack knows:
//   * the KF10 predictor holding the delivered (delayed, noisy) odometry,
//   * its own last command and the controller code and gains,
//   * the lateral disturbance correction currently applied by the controller,
//   * the recent ages of delivered odometry,
//   * the reference spline and the gate geometry.
// It never reads the true simulator state, the delay profile, the extra
// delay C, the disturbance event or the future of the disturbance.
//
// The rollout replays the same closed loop as fly() on a nominal model:
//   * nominal quadrotor (default motor time constant, no slow-motor knowledge),
//   * constant lateral force equal to the current correction, which the
//     controller keeps compensating with the same target shift,
//   * odometry delayed by the mean of the last 40 measured ages,
//   * samples already taken but not yet delivered are filled from the
//     predictor's own belief, so the rollout starts consistent with it,
//   * no measurement noise.
// Clearances use the same segment-to-post rule as fly().
//
// Included by simulate.cpp after mixer.inc, observer.h and links/horizon.h.
#include <deque>
#include <utility>

namespace model {

struct Prediction {
  double d[2]={1e9,1e9};   // predicted minimum clearance to post 0 / 1 [m]
  double bias_mm()const{return 500.*(d[1]-d[0]);}   // same sign as fit.py target
  double min_mm()const{return 1000.*std::min(d[0],d[1]);}
  int steps=0;
};

struct Snapshot {
  const Predictor* filter;   // delivered-odometry predictor (copied, not modified)
  const Command* command;    // last command sent by the controller
  int now_ms;                // decision time, multiple of 5
  double correction;         // lateral force correction in use [N]
  double age_ms;             // assumed odometry age for the rollout
  double correction_past=NAN;// correction 300 ms earlier (change detection, prior.h)
  // Test-only overrides (model_check.cpp). Never set by simulate.cpp.
  const Quad::State* truth_state=nullptr;           // true vehicle state at now
  const std::vector<State>* truth_samples=nullptr;  // true samples, index = source_ms/5
};

// Optional step change of the lateral force during the rollout (prior scenarios).
// The controller's correction follows the new force after the odometry age,
// with a first-order lag of the lateral observer (tau_ms).
struct Switch {
  int at_ms;         // simulator time of the force step
  double after;      // force after the step [N]
  double tau_ms=60.; // observer response time constant
};
inline double compensation(double before,const Switch* sw,int ms,double age){
  if(!sw)return before;
  const double t=ms-sw->at_ms-age;
  return t<=0?before:before+(sw->after-before)*(1.-std::exp(-t/sw->tau_ms));
}
inline double forceAt(double before,const Switch* sw,int ms){
  return sw&&ms>=sw->at_ms?sw->after:before;
}

// Filtered start (same as experiments/gate3d): average the last K delivered
// residuals against the path, rebuild a smooth 300 ms history along the path
// with that residual line, and feed it to a fresh KF10 predictor.
inline Predictor smoothFilter(const std::vector<State>& obs,size_t next,const Points& path,int K){
  Cubic b{path};
  Vec rp=Vec::Zero(),rv=Vec::Zero();double tbar=0;
  for(int i=0;i<K;++i){const auto& z=obs.at(next-1-i);rp+=z.p-b.at(z.t);rv+=z.v-b.at(z.t,1);tbar+=z.t;}
  rp/=K;rv/=K;tbar/=K;
  Predictor f(mode("kf10"));
  const double stamp=obs.at(next-1).t;
  for(int k=60;k>=0;--k){
    const double t=stamp-.005*k;
    f.observe(State{t,b.at(t)+rp+rv*(t-tbar),b.at(t,1)+rv});
  }
  return f;
}
inline int filterK(){   // chosen on training maps; env MODEL_K overrides
  static const int k=std::getenv("MODEL_K")?std::atoi(std::getenv("MODEL_K")):3;
  return k;
}

// Ages vector holds one entry per 5 ms tick, as in fly().
inline double recentAge(const std::vector<double>& ages,int window=40){
  const int n=std::min<int>(window,ages.size());
  if(n==0)return 0;
  return std::accumulate(ages.end()-n,ages.end(),0.)/n;
}

inline Prediction rollout(const Snapshot& s,const Points& path,const Gate& gate,
                          const Switch* sw=nullptr,double stop_x=.8,int end_ms=4000){
  Prediction out;
  Cubic b{path};
  Predictor filter=*s.filter;
  const double age=std::max(0.,s.age_ms);

  // Initial state: the controller's own belief at the decision instant.
  const State belief=forecast(filter,s.now_ms*.001,"quadratic");
  Quad quad;
  auto init=quad.getState();
  const Command& last=*s.command;
  if(s.truth_state){
    init=*s.truth_state;
    quad.setState(init);
  }else{
    init.x=belief.p;init.v=belief.v;
    init.R=Eigen::Quaterniond(last.qw,last.qx,last.qy,last.qz).normalized().toRotationMatrix();
    init.omega.setZero();
    quad.setState(init);
    const auto u=getControl(quad,last);
    init.motor_rpm<<u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3];
    quad.setState(init);
  }
  quad.setExternalMoment(Vec::Zero());
  quad.setExternalForce(Vec(0,s.correction,0));

  SO3Control ctrl;ctrl.setMass(.98);
  Command cmd=last;

  // Pending samples: (release_ms, sample). Samples taken after the last
  // delivered stamp and up to now come from the predictor's belief.
  std::deque<std::pair<double,State>> pending;
  const int first=int(std::floor(filter.stamp()*1000.+1e-6))+5;
  for(int src=first-first%5;src<s.now_ms;src+=5){
    if(src*.001<=filter.stamp()+1e-9)continue;
    pending.emplace_back(src+age,s.truth_samples?s.truth_samples->at(src/5)
                                               :forecast(*s.filter,src*.001,"quadratic"));
  }

  Vec prev=quad.getState().x;
  for(int ms=s.now_ms;ms<=end_ms;++ms){
    const auto state=quad.getState();
    if(!state.x.allFinite())break;
    for(int side=0;side<2;++side){
      const auto& c=gate[side];
      const double u=fraction(prev,state.x,c.center);
      const Vec point=prev+u*(state.x-prev);
      out.d[side]=std::min(out.d[side],(point-c.center).head<2>().norm()-body-c.radius);
    }
    prev=state.x;
    if(state.x.x()>stop_x||ms==end_ms)break;
    if(sw)quad.setExternalForce(Vec(0,forceAt(s.correction,sw,ms),0));
    if(ms%5==0){
      pending.emplace_back(ms+age,State{ms*.001,state.x,state.v});
      while(!pending.empty()&&pending.front().first<=ms){
        filter.observe(pending.front().second);
        pending.pop_front();
      }
      if(filter.ready()){
        const auto pred=forecast(filter,ms*.001,"quadratic");
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        const double t=(ms-ms%10)*.001;
        Vec target=b.at(t);
        target.y()-=compensation(s.correction,sw,ms,age)/KX;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(KX,KX,6.2),Vec(KV,KV,4.));
        const auto q=ctrl.getComputedOrientation();
        cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
    }
    const auto u=getControl(quad,cmd);
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    quad.step(.001);
    ++out.steps;
  }
  return out;
}

// One-dimensional search over the same lateral shape used by once/twice.
// Returns the applied amplitude (mm toward post 0) and updates path.
inline double search(const Snapshot& s,Points& path,const Gate& gate,int stage,
                     Prediction* chosen=nullptr,int grid=13){
  const double cap=stage?100.:90.;
  double best=-1e18,move=0;
  Prediction keep;
  for(int i=0;i<grid;++i){
    const double mm=-cap+2.*cap*i/(grid-1);
    Points cand=recenter::shifted(path,gate,stage,mm);
    if(std::abs(mm)>1e-9&&!valid(cand,gate))continue;
    const auto p=rollout(s,std::abs(mm)>1e-9?cand:path,gate);
    // Tie-break toward the smaller move.
    if(p.min_mm()>best+1e-6||(std::abs(p.min_mm()-best)<=1e-6&&std::abs(mm)<std::abs(move))){
      best=p.min_mm();move=mm;keep=p;
    }
  }
  if(std::abs(move)>1e-9)path=recenter::shifted(path,gate,stage,move);
  if(chosen)*chosen=keep;
  return move;
}

}  // namespace model
