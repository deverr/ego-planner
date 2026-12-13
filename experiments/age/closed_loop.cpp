#include "bench.h"
#include <bspline_opt/uniform_bspline.h>
#include <quadrotor_simulator/Quadrotor.h>
#include <so3_control/SO3Control.h>
#include <uav_utils/geometry_utils.h>
#include "mixer.inc"

using Quad = QuadrotorSimulator::Quadrotor;
using Spline = ego_planner::UniformBspline;

// Synthetic spline paths, not the output of an obstacle planner.
struct Path {
  Spline p,v,a;
  Path(int seed) {
    std::mt19937 gen(seed);
    std::uniform_real_distribution<double> u(0.,1.);
    const double rate=.8+.43*u(gen), radius=1.6+1.4*u(gen);
    const double phase=6.28*u(gen);
    Eigen::MatrixXd points(3,40);
    for(int i=0;i<40;++i) {
      const double t=.4*std::max(i-3,0), s=rate*t;
      V pt(radius*std::sin(s),.75*radius*std::sin(1.45*s+phase),3+.45*std::sin(.83*s));
      if(seed%3==1) pt.y()=radius*std::cos(s);
      if(seed%3==2) pt.y()+=.20*std::sin(3.5*s);
      points.col(i)=pt;
    }
    p.setUniformBspline(points,3,.4);
    v=p.getDerivative(); a=v.getDerivative();
  }
};
void run(int seed, Schedule schedule, const std::string& method, bool noisy,
         std::vector<V>& nominal) {
  Quad quad;
  Path path(seed);
  auto initial=quad.getState();
  initial.x=path.p.evaluateDeBoorT(0);
  initial.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/
                              (4*quad.getPropellerThrustCoefficient())));
  quad.setState(initial);
  quad.setExternalMoment(V::Zero());
  quad.setExternalForce(V::Zero());
  SO3Control controller;
  controller.setMass(.98);
  Command cmd{};
  cmd.qw=1;
  cmd.force[2]=.98*9.81;
  cmd.kR[0]=cmd.kR[1]=cmd.kR[2]=1.;
  cmd.kOm[0]=cmd.kOm[1]=.07; cmd.kOm[2]=.1;
  Channel link(12000+seed,schedule);
  const bool corrected=method.find("+")!=std::string::npos;
  Predictor filter(mode(method.substr(0,method.find("+"))));
  const bool use_nominal=method.find("+nom")!=std::string::npos;
  const bool mean=method.find("+mean")!=std::string::npos;
  const double lag=mean ? calibratedLag(schedule) : (use_nominal ? .001*schedule.base : 0.);
  const bool shift=use_nominal || mean || method.find("+shift")!=std::string::npos;
  Residual residual(shift || method.find("+lp")!=std::string::npos);
  std::mt19937 noise(9000+seed);
  std::normal_distribution<double> sample;
  Errors track,p,v,age,drift,delta_force;
  V previous_force=V::Zero();
  const bool capture=schedule.name=="zero" && method=="raw";
  double maxerr=0;
  bool failed=false;
  V rp=initial.x, rv=V::Zero(),ra=V::Zero();
  for (int ms=0;ms<14000;++ms) {
    const double t=ms*.001;
    auto state=quad.getState();
    if(ms%5==0) {
      State measurement{t,state.x,state.v};
      if (noisy) for(int j=0;j<3;++j) {
        measurement.p[j]+=.002*sample(noise);
        measurement.v[j]+=.02*sample(noise);
      }
      link.push(ms,measurement);
    }
    link.deliver(ms,filter,corrected? &residual : nullptr,shift,lag);
    if(ms%10==0) {
      rp=path.p.evaluateDeBoorT(t);
      rv=path.v.evaluateDeBoorT(t);
      ra=path.a.evaluateDeBoorT(t);
    }
    if(ms%5==0 && filter.ready()) {
      const auto pred=filter.predict(t);
      controller.setPosition(pred.p);
      controller.setVelocity(pred.v);
      const V kx(5.7,5.7,6.2), kv(3.4,3.4,4.0);
      V target=rv;
      if (corrected) {
        target+=.98*residual.correction(t).cwiseQuotient(kv);
        residual.record(t,ra+(kx.cwiseProduct(rp-pred.p)+kv.cwiseProduct(target-pred.v))/.98);
      }
      controller.calculateControl(rp,target,ra,0,0,kx,kv);
      auto q=controller.getComputedOrientation();
      cmd.qw=q.w(); cmd.qx=q.x(); cmd.qy=q.y(); cmd.qz=q.z();
      for(int j=0;j<3;++j) cmd.force[j]=controller.getComputedForce()[j];
      if(ms>=2000) {
        const double e=(state.x-path.p.evaluateDeBoorT(t)).norm();
        maxerr=std::max(maxerr,e);
        if(capture) nominal.push_back(state.x);
        drift.add((state.x-nominal.at(track.values.size())).norm());
        delta_force.add((controller.getComputedForce()-previous_force).norm());
        track.add(e);
        p.add((pred.p-state.x).norm());
        v.add((pred.v-state.v).norm());
        age.add(1000*(t-filter.stamp()));
        if(e>2.0 || state.x.z()<=0) failed=true;
      }
      previous_force=controller.getComputedForce();
    }
    const auto u=getControl(quad,cmd);
    for(double rpm:u.rpm) if(!std::isfinite(rpm)) throw std::runtime_error("nonfinite control");
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    quad.step(.001);
  }
  std::cout<<seed<<','<<noisy<<','<<schedule.name<<','<<method<<','<<track.values.size()<<','
           <<age.mean()<<','<<p.rms()<<','<<v.rms()<<','<<track.rms()<<','<<track.p95()<<','
           <<maxerr<<','<<failed<<','<<drift.rms()<<','<<delta_force.rms()<<'\n';
}
int main(int argc,char** argv) {
  std::cout<<std::setprecision(10)<<"seed,noisy,profile,method,n,age_ms,pos_rmse_m,vel_rmse_mps,track_rmse_m,track_p95_m,max_error_m,failure,drift_rmse_m,delta_force_rms_N\n";
  int from=argc>1 ? std::stoi(argv[1]):101;
  int to=argc>2 ? std::stoi(argv[2]):124;
  auto arms=methods;
  auto profiles=schedules;
  if(argc>3 && std::string(argv[3])=="timing") {
    arms={"raw","kf10+lp","kf10+nom","kf10+mean","multi+lp","multi+nom","multi+mean"};
    profiles.push_back({"switch",45,5});
  } else if(argc>3 && std::string(argv[3])=="alignment") {
    arms={"raw","kf10","kf10+lp","kf10+shift","multi","multi+lp","multi+shift"};
  } else if(argc>3) {
    const std::string option=argv[3];
    if(option!="residual" && option!="lowpass") throw std::invalid_argument("unknown experiment");
    for(const auto& m:methods) arms.push_back(m+(option=="lowpass"?"+lp":"+res"));
  }
  for(int seed=from;seed<=to;++seed) {
    for(bool noisy:{false,true}) {
      std::vector<V> nominal;
      for(auto schedule:profiles) for(auto& method:arms)
        run(seed,schedule,method,noisy,nominal);
    }
    std::cout.flush();
  }
}
