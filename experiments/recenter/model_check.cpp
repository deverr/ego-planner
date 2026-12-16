// ROS-free unit check for model.h.
// When the rollout model is exact (nominal motors, constant known lateral force
// equal to the correction, constant odometry delay, no noise), the predicted
// post clearances must reproduce the "true" closed loop closely. Any larger
// mismatch is an implementation error in the rollout, not a modelling choice.
#include "planner.h"
using namespace recenter;
#include "../age/bench.h"
#include <quadrotor_simulator/Quadrotor.h>
#include <so3_control/SO3Control.h>
#include <uav_utils/geometry_utils.h>
#include "mixer.inc"
#include "gains.h"
#include <random>
#include <cstdio>
#include <cstdlib>
using namespace clearance;
using Quad=QuadrotorSimulator::Quadrotor;
double fraction(const Vec& p,const Vec& q,const Vec& c){
  Eigen::Vector2d v=(q-p).head<2>(),r=(p-c).head<2>();
  return std::max(0.,std::min(1.,-r.dot(v)/std::max(v.squaredNorm(),1.e-24)));
}
#include "../links/horizon.h"
#include "model.h"

struct Truth { double d[2]; model::Prediction pred,oracle; bool ok; };

Truth run(int seed,int delay_ms,double force,const model::Switch* sw=nullptr){
  std::mt19937 gen(79999+seed);
  std::uniform_real_distribution<double> u(0.,1.);
  double speed=2.25+.95*u(gen),sign=u(gen)<.5?1:-1;
  double r=.22+.19*u(gen),s=.24+.15*u(gen);
  double y=sign*(.26+.27*u(gen)),spare=.025+.08*u(gen);
  Gate gate{{{Vec(0,y,2.),r},{Vec(0,y-sign*(2*body+r+s+spare),2.),s}}};
  Points q(3,knots+3);
  for(int i=0;i<q.cols();++i)q.col(i)=Vec(speed*((i-1)*knot-2.),0.,2.);
  const double center=y-sign*(body+r+spare*.5);
  for(int i=3;i<16;++i){
    double z=std::min(1.,std::min(i-2,16-i)/6.);
    q(1,i)=center*z*z*z*(10+z*(-15+6*z));
  }
  Truth out{{1e9,1e9},{},{},valid(q,gate)};
  if(!out.ok)return out;
  Cubic b{q};
  Quad quad;auto init=quad.getState();
  init.x=b.at(0);init.v=b.at(0,1);
  init.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/(4*quad.getPropellerThrustCoefficient())));
  quad.setState(init);quad.setExternalMoment(Vec::Zero());
  quad.setExternalForce(Vec(0,force,0));
  SO3Control ctrl;ctrl.setMass(.98);
  Command cmd{};cmd.qw=1;cmd.force[2]=.98*9.81;
  cmd.kR[0]=cmd.kR[1]=cmd.kR[2]=1.;cmd.kOm[0]=cmd.kOm[1]=.07;cmd.kOm[2]=.1;
  Predictor filter(mode("kf10"));
  std::vector<State> obs;std::vector<double> ages;size_t next=0;
  Vec last=init.x;
  for(int ms=0;ms<=4000;++ms){
    quad.setExternalForce(Vec(0,model::forceAt(force,sw,ms),0));
    auto state=quad.getState();
    for(int side=0;side<2;++side){
      auto& c=gate[side];
      double f=fraction(last,state.x,c.center);
      Vec point=last+f*(state.x-last);
      out.d[side]=std::min(out.d[side],(point-c.center).head<2>().norm()-body-c.radius);
    }
    last=state.x;
    if(ms==4000)break;
    if(ms%5==0){
      obs.push_back(State{ms*.001,state.x,state.v});
      while(next<obs.size()&&5*int(next)+delay_ms<=ms){filter.observe(obs[next]);++next;}
      ages.push_back(next?ms-5.*(next-1):0.);
      if(ms==1450){
        model::Snapshot snap{&filter,&cmd,ms,force,model::recentAge(ages)};
        out.pred=model::rollout(snap,q,gate,sw);
        // Same rollout started from the true state and the true undelivered samples.
        // With an exact model this must reproduce the truth: tests the code, not the model.
        model::Snapshot exact=snap;
        exact.truth_state=&state;exact.truth_samples=&obs;exact.age_ms=delay_ms;
        out.oracle=model::rollout(exact,q,gate,sw);
      }
      if(filter.ready()){
        const auto pred=forecast(filter,ms*.001,"quadratic");
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        const double t=(ms-ms%10)*.001;
        Vec target=b.at(t);target.y()-=model::compensation(force,sw,ms,delay_ms)/KX;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(KX,KX,6.2),Vec(KV,KV,4.));
        const auto o=ctrl.getComputedOrientation();
        cmd.qw=o.w();cmd.qx=o.x();cmd.qy=o.y();cmd.qz=o.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
    }
    const auto c=getControl(quad,cmd);
    quad.setInput(c.rpm[0],c.rpm[1],c.rpm[2],c.rpm[3]);
    quad.step(.001);
  }
  return out;
}

int main(){
  if(std::getenv("CHECK_SOFT")){KX=4.0;KV=2.8;}   // same check with the "soft" gains
  std::printf("switch,seed,delay_ms,force,true_d0_mm,true_d1_mm,pred_d0_mm,pred_d1_mm,err_bias_mm,oracle_err_bias_mm,oracle_err_min_mm,steps\n");
  double worst=0,worstCausal=0;int n=0;
  struct Case{const char* name;double after;bool on;};
  for(Case k:{Case{"none",0,false},Case{"flip",-1,true},Case{"stop",0,true}})
  for(int seed=7217;seed<7247;++seed)for(int delay:{0,50,100})for(double f:{-.25,0.,.25}){
    if(k.on&&f==0.)continue;
    model::Switch sw{1550,k.after*f};
    auto t=run(seed,delay,f,k.on?&sw:nullptr);
    if(!t.ok)continue;
    const double e=500.*((t.pred.d[1]-t.pred.d[0])-(t.d[1]-t.d[0]));
    const double eo=500.*((t.oracle.d[1]-t.oracle.d[0])-(t.d[1]-t.d[0]));
    const double em=1e3*(std::min(t.oracle.d[0],t.oracle.d[1])-std::min(t.d[0],t.d[1]));
    worst=std::max({worst,std::abs(eo),std::abs(em)});worstCausal=std::max(worstCausal,std::abs(e));++n;
    std::printf("%s,%d,%d,%.2f,%.3f,%.3f,%.3f,%.3f,%.4f,%.6f,%.6f,%d\n",k.name,seed,delay,f,1e3*t.d[0],1e3*t.d[1],
                1e3*t.pred.d[0],1e3*t.pred.d[1],e,eo,em,t.pred.steps);
  }
  std::fprintf(stderr,"cases %d, exact-start worst error %.6f mm, causal worst |bias error| %.3f mm\n",
               n,worst,worstCausal);
  // Code test: started from the true state, the rollout must match the truth.
  // The causal error is information loss (stale odometry), reported, not tested.
  return n==0||worst>.01;
}
