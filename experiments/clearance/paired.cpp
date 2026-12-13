// Simulation only. Two alternative obstacle placements per trajectory.
// Obstacle radius cancels in the reference-minus-actual clearance loss.
#include "../age/bench.h"
#include <bspline_opt/uniform_bspline.h>
#include <quadrotor_simulator/Quadrotor.h>
#include <so3_control/SO3Control.h>
#include <uav_utils/geometry_utils.h>
#include "mixer.inc"
using Quad=QuadrotorSimulator::Quadrotor;
using Spline=ego_planner::UniformBspline;
constexpr int end_ms=6000, pass_ms=3500;
struct Ref {V p,v,a;};
double segment(const V& p,const V& q,const V& center) {
  Eigen::Vector2d r=(p-center).head<2>(), d=(q-p).head<2>();
  double u=std::max(0.,std::min(1.,-r.dot(d)/std::max(1e-24,d.squaredNorm())));
  return (r+u*d).norm();
}
struct Path {
  int seed;
  std::vector<Ref> ref;
  V normal,axis[2];
  double planned[2]={1e6,1e6};
  Path(int s,bool mixed):seed(s) {
    std::mt19937 g(81000+s);
    std::uniform_real_distribution<double> u(0,1);
    const double speed=1.9+2.0*u(g), w=.85+1.25*u(g), amp=(.4+2.4*u(g))/(w*w);
    const double phase=6.28318530718*u(g),angle=6.28318530718*u(g);
    const Eigen::AngleAxisd rot(angle,V::UnitZ());
    const double phase2=6.28318530718*u(g), w2=2.2+1.1*u(g);
    Eigen::MatrixXd cp(3,28);
    for(int i=0;i<cp.cols();++i) {
      double t=.25*(i-1)-.001*pass_ms;
      double y=amp*std::cos(w*t+phase);
      if(mixed) y=.65*y+(.95/(w2*w2))*std::cos(w2*t+phase2);
      cp.col(i)=rot*V(speed*t,y,2.);
    }
    Spline p(cp,3,.25),v=p.getDerivative(),a=v.getDerivative();
    for(int i=0;i<=end_ms;++i) {
      double t=.001*i;
      ref.push_back({p.evaluateDeBoorT(t),v.evaluateDeBoorT(t),a.evaluateDeBoorT(t)});
    }
    normal=V::UnitZ().cross(ref[pass_ms].v).normalized();
    for(int j=0;j<2;++j) {
      axis[j]=ref[pass_ms].p+(j?-.9:.9)*normal;
      for(int i=1;i<=end_ms;++i)
        planned[j]=std::min(planned[j],segment(ref[i-1].p,ref[i].p,axis[j]));
    }
  }
};
const std::vector<Schedule> profiles={{"zero",0,0},{"fixed20",20,0},{"fixed50",50,0},
  {"fixed70",70,0},{"fixed100",100,0},{"fifo50",50,25}};
void fly(const Path& path,Schedule schedule,const std::string& arm) {
  Quad quad;
  auto initial=quad.getState();
  initial.x=path.ref[0].p;
  initial.v=path.ref[0].v;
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
  Channel link(22000+path.seed,schedule);
  Predictor f(mode(arm));
  std::mt19937 rng(95000+path.seed);
  std::normal_distribution<double> noise;
  Errors track,age;
  double actual[2]={1e6,1e6},low=1e6,peak=0;
  V prev=initial.x,err=V::Zero();
  for(int ms=0;ms<=end_ms;++ms) {
    const double t=ms*.001;
    auto state=quad.getState();
    if(!state.x.allFinite()) throw std::runtime_error("nonfinite");
    low=std::min(low,state.x.z());
    for(int j=0;j<2;++j) actual[j]=std::min(actual[j],segment(prev,state.x,path.axis[j]));
    prev=state.x;
    if(ms==pass_ms) err=state.x-path.ref[ms].p;
    if(ms>=1500 && ms<=5500) {
      double e=(state.x-path.ref[ms].p).norm();
      track.add(e); peak=std::max(peak,e);
    }
    if(ms==end_ms) break;
    if(ms%5==0) {
      State y{t,state.x,state.v};
      for(int k=0;k<3;++k) {y.p[k]+=.002*noise(rng);y.v[k]+=.02*noise(rng);}
      link.push(ms,y);
    }
    link.deliver(ms,f);
    if(ms%5==0 && f.ready()) {
      if(ms>=1500 && ms<=5500) age.add(1000*(t-f.stamp()));
      auto pred=f.predict(t);
      controller.setPosition(pred.p);
      controller.setVelocity(pred.v);
      const auto& r=path.ref[ms-ms%10];
      controller.calculateControl(r.p,r.v,r.a,0,0,V(5.7,5.7,6.2),V(3.4,3.4,4.));
      auto q=controller.getComputedOrientation();
      cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
      for(int k=0;k<3;++k)cmd.force[k]=controller.getComputedForce()[k];
    }
    auto u=getControl(quad,cmd);
    for(double rpm:u.rpm)if(!std::isfinite(rpm))throw std::runtime_error("nonfinite command");
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    quad.step(.001);
  }
  auto& r=path.ref[pass_ms];
  for(int j=0;j<2;++j) {
    const V n=(j?-1.:1.)*path.normal;
    std::cout<<path.seed<<','<<arm<<','<<schedule.name<<','<<j<<','<<age.mean()<<','<<age.p95()
      <<','<<track.rms()<<','<<peak<<','<<low<<','<<path.planned[j]<<','<<actual[j]<<','
      <<err.dot(n)<<','<<err.dot(r.v.normalized())<<','<<r.v.norm();
    for(int offset:{0,250,500,750,1000}) {
      const auto& a=path.ref[pass_ms-offset].a;
      std::cout<<','<<n.dot(a)<<','<<n.dot(a.cwiseAbs().cwiseProduct(a));
    }
    std::cout<<'\n';
  }
}
int main(int argc,char** argv) {
  std::cout<<std::setprecision(11)<<"seed,arm,profile,side,age_ms,p95_ms,rmse,peak,zmin,plan,actual,normal,tangent,speed,a0,b0,a1,b1,a2,b2,a3,b3,a4,b4\n";
  for(int i=std::stoi(argv[1]);i<=std::stoi(argv[2]);++i){
    Path p(i,argc==4 && std::string(argv[3])=="mixed");
    for(auto arm:{"raw","kf10"}) {
      if(argc==4 && std::string(argv[3])=="match") fly(p,{"fixed60",60,0},arm);
      else for(auto sched:profiles)fly(p,sched,arm);
    }
    std::cout.flush();
  }
}
