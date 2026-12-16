// Three-dimensional gate: two posts and two bars, lateral and vertical
// disturbances, delayed odometry, two causal corrections per axis.
// ROS-free: reuses the repository's quadrotor dynamics, SO(3) controller,
// motor mixer and KF10 age predictor. The reference is a smooth cubic
// B-spline through the gate centre (no EGO search: EGO's corridor is 2-D).
//
//   sim3d check                          exact-start rollout test
//   sim3d train <first> <last> <out.csv>  training flights (9 actions)
//   sim3d test  <first> <last> <out.csv>  test rules (needs models3d.inc)
#include "../recenter/planner.h"
using namespace recenter;
#include "../age/bench.h"
#include <quadrotor_simulator/Quadrotor.h>
#include <so3_control/SO3Control.h>
#include <uav_utils/geometry_utils.h>
#include "mixer.inc"
#include <fstream>
#include <sstream>
#include <map>
#include <deque>
#include <cstdio>
#include <cstdlib>
using namespace clearance;
using Quad=QuadrotorSimulator::Quadrotor;
double fraction(const Vec& p,const Vec& q,const Vec& c){
  Eigen::Vector2d v=(q-p).head<2>(),r=(p-c).head<2>();
  return std::max(0.,std::min(1.,-r.dot(v)/std::max(v.squaredNorm(),1.e-24)));
}
#include "../links/horizon.h"
#include "../disturbance/observer.h"
#if __has_include("models3d.inc")
#include "models3d.inc"
#define HAVE_MODELS 1
#endif

constexpr double HALF=.08;            // vehicle half height [m]; horizontal radius is body=.33
inline double KX=5.7,KV=3.4,KXZ=6.2,KVZ=4.0;   // "soft" family changes them in main()
constexpr double MASS=.98,G=9.81;
constexpr int NF=72;
#ifndef SELECTED_K
#define SELECTED_K 12
#endif


// ---------------------------------------------------------------- geometry
struct Frame {
  double yp[2],rp[2];   // posts: lateral centre and radius (vertical cylinders at x=0)
  double zb,zt,rb,rt;   // bars: height and radius (horizontal cylinders along y at x=0)
  double yc,zc,spare_y,spare_z,speed;
  int sign;             // +1 if post 0 has the larger y
};
// D[0], D[1] posts; D[2] bottom bar; D[3] top bar.
inline void clearances(const Vec& p,const Frame& f,double D[4]){
  for(int j=0;j<2;++j)D[j]=std::hypot(p.x(),p.y()-f.yp[j])-body-f.rp[j];
  const double dx=std::max(std::abs(p.x())-body,0.);
  const double zs[2]={f.zb,f.zt},rs[2]={f.rb,f.rt};
  for(int k=0;k<2;++k){
    const double dz=std::max(std::abs(p.z()-zs[k])-HALF,0.);
    D[2+k]=std::hypot(dx,dz)-rs[k];
  }
}
inline double biasY(const double D[4]){return 500.*(D[1]-D[0]);}   // + : closer to post 0
inline double biasZ(const double D[4]){return 500.*(D[3]-D[2]);}   // + : closer to the bottom bar

Frame makeFrame(int seed){
  std::mt19937 gen(79999+seed);           // lateral layout as in recenter/simulate.cpp
  std::uniform_real_distribution<double> u(0.,1.);
  Frame f;
  f.speed=2.25+.95*u(gen);
  const double sign=u(gen)<.5?1:-1;
  const double r=.22+.19*u(gen),s=.24+.15*u(gen);
  const double y=sign*(.26+.27*u(gen)),spare=.025+.08*u(gen);
  f.yp[0]=y;f.rp[0]=r;f.yp[1]=y-sign*(2*body+r+s+spare);f.rp[1]=s;
  f.sign=f.yp[0]>f.yp[1]?1:-1;
  f.spare_y=spare;f.yc=y-sign*(body+r+spare*.5);
  std::mt19937 gz(31337+seed);             // vertical layout
  f.zc=2.+(-.25+.5*u(gz));
  f.rb=.04+.04*u(gz);f.rt=.04+.04*u(gz);
  f.spare_z=.025+.08*u(gz);
  f.zb=f.zc-(HALF+f.spare_z*.5+f.rb);
  f.zt=f.zc+(HALF+f.spare_z*.5+f.rt);
  return f;
}
Points anchorPath(const Frame& f){
  Points q(3,knots+3);
  for(int i=0;i<q.cols();++i){
    double s=0;
    if(i>=3&&i<16){double z=std::min(1.,std::min(i-2,16-i)/6.);s=z*z*z*(10+z*(-15+6*z));}
    q.col(i)=Vec(f.speed*((i-1)*knot-2.),f.yc*s,2.+(f.zc-2.)*s);
  }
  return q;
}
// ---------------------------------------------------------------- out-of-distribution families
// env SIM3D_OOD = early | late | strong | weak | ramp | gust | soft      (disturbance / controller)
//              | perc5 | perc10 | perc20 | shrink | shrink10 | jitter10 (gate perception)
// Unset: nothing changes (reproduces the main 3-D results exactly).
std::string& familySlot(){
  static std::string f=std::getenv("SIM3D_OOD")?std::getenv("SIM3D_OOD"):"";
  return f;
}
const std::string& family(){return familySlot();}   // arb mode sets the family per flight
bool perceptionFamily(){
  const auto& f=family();
  return f=="perc5"||f=="perc10"||f=="perc20"||f=="shrink"||f=="shrink10"||f=="jitter10";
}
// Error of edge e (0,1 posts: lateral; 2,3 bars: vertical) seen at stage (0 preflight, 1 at 1.45 s, 2 at 1.70 s).
double perceptionError(int seed,int e,int stage){
  if(!perceptionFamily())return 0;
  const auto& f=family();
  auto draw=[&](int salt){std::mt19937 r(salt+seed);std::normal_distribution<double> n;double z[4];for(double& v:z)v=n(r);return z[e];};
  const double scale=stage==0?1.:stage==1?.5:.25;
  if(f=="shrink")return .020*draw(565600)*scale;
  if(f=="shrink10")return .010*draw(565600)*scale;
  if(f=="jitter10")return .010*draw(565600+7919*stage);
  return .001*std::stod(f.substr(4))*draw(565600);
}
Frame perceived(const Frame& t,int seed,int stage){
  if(!perceptionFamily())return t;
  Frame f=t;
  for(int j=0;j<2;++j)f.yp[j]+=perceptionError(seed,j,stage);
  f.zb+=perceptionError(seed,2,stage);f.zt+=perceptionError(seed,3,stage);
  f.sign=f.yp[0]>f.yp[1]?1:-1;
  f.yc=.5*((f.yp[0]-f.sign*f.rp[0])+(f.yp[1]+f.sign*f.rp[1]));
  f.spare_y=std::abs(f.yp[0]-f.yp[1])-f.rp[0]-f.rp[1]-2*body;
  f.zc=.5*((f.zb+f.rb)+(f.zt-f.rt));
  f.spare_z=(f.zt-f.rt)-(f.zb+f.rb)-2*HALF;
  return f;
}

// Control-polygon dynamics limits and sampled reference clearance >= 1 mm, crossing inside.
bool valid3(const Points& q,const Frame& f){
  for(int i=1;i<q.cols();++i){
    const Vec v=(q.col(i)-q.col(i-1))/knot;
    if(v.norm()>4.3||v.x()<1.)return false;
    if(i>1&&((q.col(i)-2*q.col(i-1)+q.col(i-2))/(knot*knot)).norm()>2.8)return false;
  }
  Cubic b{q};
  double m[4]={1e9,1e9,1e9,1e9},D[4];
  Vec prev=b.at(1.);
  bool crossed=false;
  for(int k=1000;k<=3000;++k){
    const Vec p=b.at(k*.001);
    clearances(p,f,D);
    for(int j=0;j<4;++j)m[j]=std::min(m[j],D[j]);
    if(!crossed&&prev.x()<0&&p.x()>=0){
      crossed=true;
      const double y=p.y(),z=p.z();
      if((y-f.yp[0])*(y-f.yp[1])>=0||z<=f.zb||z>=f.zt)return false;
    }
    prev=p;
  }
  return crossed&&*std::min_element(m,m+4)>=.001;
}
// Reference imbalance of a path for a frame: (B_y, B_z) of the reference itself [mm].
std::pair<double,double> referenceImbalance(const Points& q,const Frame& f){
  Cubic b{q};
  double m[4]={1e9,1e9,1e9,1e9},D[4];
  for(int k=1000;k<=3000;++k){clearances(b.at(k*.001),f,D);for(int j=0;j<4;++j)m[j]=std::min(m[j],D[j]);}
  return {biasY(m),biasZ(m)};
}

// Shapes as recenter: stage 0 moves control points 9..13, stage 1 moves 10..14.
// axis 0: mm toward post 0; axis 1: mm downward (toward the bottom bar).
Points shifted3(const Points& base,const Frame& f,int stage,int axis,double mm){
  static constexpr double shape[][5]={{.6,1.,1.,.8,.35},{1.,1.6,1.6,1.,.4}};
  Points q=base;
  for(int k=0;k<5;++k){
    if(axis==0)q(1,9+stage+k)+=.001*f.sign*mm*shape[stage][k];
    else q(2,9+stage+k)-=.001*mm*shape[stage][k];
  }
  return q;
}
double apply3(Points& path,const Frame& f,int stage,int axis,double request){
  const double cap=stage?100.:90.;
  double move=std::clamp(request,-cap,cap);
  if(!std::isfinite(move)||std::abs(move)<1e-7)return 0;
  if(!valid3(shifted3(path,f,stage,axis,move),f)){
    double lo=0.,hi=1.;
    for(int i=0;i<14;++i){
      const double m=(lo+hi)*.5;
      if(valid3(shifted3(path,f,stage,axis,move*m),f))lo=m;else hi=m;
    }
    move*=lo;
  }
  if(std::abs(move)>1e-12)path=shifted3(path,f,stage,axis,move);
  return move;
}

// ---------------------------------------------------------------- disturbance
int switchAt(int seed,int salt){
  std::mt19937 rng(salt+seed);
  const bool slow=seed>7456&&seed<=7576;
  return std::uniform_int_distribution<int>(slow?1050:1260,slow?1450:1580)(rng);
}
double magnitude(int seed,int salt){
  std::mt19937 rng(salt+seed);
  return std::uniform_real_distribution<double>(.13,.31)(rng);
}
int switchFor(int seed,int salt){
  if(family()=="early")return 800+int(std::mt19937(salt+100+seed)()%351);
  if(family()=="late")return 1750+int(std::mt19937(salt+100+seed)()%201);
  return switchAt(seed,salt);
}
double magnitudeFor(int seed,int salt){
  std::mt19937 rng(salt+100+seed);
  if(family()=="strong")return std::uniform_real_distribution<double>(.33,.45)(rng);
  if(family()=="weak")return std::uniform_real_distribution<double>(.05,.12)(rng);
  return magnitude(seed,salt);
}
struct Axis { double before,after; int change; std::vector<double> gust; };
Axis eventAxis(int seed,const string& event,int axis){
  const bool pos=axis==0?(std::mt19937(753100+seed)()&1):(std::mt19937(753200+seed)()&1);
  const double w=(pos?1.:-1.)*(axis==0?magnitudeFor(seed,711313):magnitudeFor(seed,711500));
  const double before=(event=="quiet"||event=="onset"||event=="other")?0:w;
  const double after=(event=="quiet"||event=="stop")?0:((event=="flip"||event=="other")?-w:w);
  Axis a{before,after,axis==0?switchFor(seed,991200):switchFor(seed,991400),{}};
  if(family()=="gust"){   // OU gust, std 0.08 N, 150 ms, independent per axis and event
    std::mt19937 g(424200+13*seed+31*int(event[0])+int(event.size())+7777*axis);
    std::normal_distribution<double> n;double v=0;
    for(int k=0;k<=4000;++k){v+=-v/150.+.08*std::sqrt(2./150.)*n(g);a.gust.push_back(v);}
  }
  return a;
}
double forceAt(const Axis& a,int ms){
  if(family().empty())return ms>=a.change?a.after:a.before;
  double f=ms>=a.change?a.after:a.before;
  if(family()=="ramp")f=a.before+(a.after-a.before)*std::clamp((ms-a.change)/500.,0.,1.);
  if(!a.gust.empty())f+=a.gust[ms];
  return f;
}

// Vertical force observer: momentum vs. integrated commanded vertical force
// with a first-order thrust lag of the nominal motor time constant.
class VerticalObserver {
  double thrust=MASS*G,impulse=0,drag=0,est=0;
  std::vector<double> ci{0.},mom;
  int used=-1;
 public:
  void command(double fz,int end_ms){
    thrust+=(fz-thrust)*.001*30.;
    impulse+=(thrust-MASS*G)*.001;
    if(end_ms%5==0)ci.push_back(impulse);
  }
  void observe(int source,double vz,double speed){
    if(source!=int(mom.size())||source>=int(ci.size()))throw std::logic_error("vertical source");
    drag+=.1*3.14159265*.26*.26*speed*vz*.005;
    mom.push_back(MASS*vz+drag);
  }
  double update(){
    const int j=int(mom.size())-1;
    if(j<60)return 0;
    if(j!=used){
      double slope=0;
      for(int i=0;i<=60;++i)slope+=(i-30)*(mom[j-60+i]-ci[j-60+i]);
      slope/=.005*18910.;
      const double alpha=1-std::exp(-.005*(used<0?1:j-used)/.060);
      est+=alpha*(std::clamp(slope,-.5,.5)-est);
      used=j;
    }
    return est;
  }
};

// ---------------------------------------------------------------- learned models
#ifdef HAVE_MODELS
double linear(const Lin& m,const Features& x){
  // design: x, then x[3:] times each centred age (as recenter/fit.py expanded()).
  std::vector<double> d(x.begin(),x.end());
  for(int a=0;a<3;++a)for(int k=3;k<NF;++k)d.push_back(x[k]*((x[a]-100.)*.01));
  if(int(d.size())!=m.n)throw std::logic_error("model dimension");
  double z=m.b;
  for(int i=0;i<m.n;++i)z+=(d[i]-m.mu[i])/m.sd[i]*m.w[i];
  return z;
}
#endif

// ---------------------------------------------------------------- physics rollout
struct Snapshot {
  const Predictor* filter; const Command* command; int now_ms;
  double corrY,corrZ,age_ms;
  double netY=0,netZ=0;   // extra uncompensated force assumed in the rollout (residual re-estimate)
  const Quad::State* truth_state=nullptr;           // check mode only
  const std::vector<State>* truth_samples=nullptr;  // check mode only
};
struct Pred { double D[4]={1e9,1e9,1e9,1e9}; };
Pred rollout(const Snapshot& s,const Points& path,const Frame& f){
  Pred out;
  Cubic b{path};
  Predictor filter=*s.filter;
  const double age=std::max(0.,s.age_ms);
  const State belief=forecast(filter,s.now_ms*.001,"quadratic");
  Quad quad;auto init=quad.getState();
  const Command& last=*s.command;
  if(s.truth_state){init=*s.truth_state;quad.setState(init);}
  else{
    init.x=belief.p;init.v=belief.v;
    init.R=Eigen::Quaterniond(last.qw,last.qx,last.qy,last.qz).normalized().toRotationMatrix();
    init.omega.setZero();quad.setState(init);
    const auto u=getControl(quad,last);
    init.motor_rpm<<u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3];quad.setState(init);
  }
  quad.setExternalMoment(Vec::Zero());
  quad.setExternalForce(Vec(0,s.corrY+s.netY,s.corrZ+s.netZ));
  SO3Control ctrl;ctrl.setMass(MASS);
  Command cmd=last;
  std::deque<std::pair<double,State>> pending;
  const int first=int(std::floor(filter.stamp()*1000.+1e-6))+5;
  for(int src=first-first%5;src<s.now_ms;src+=5){
    if(src*.001<=filter.stamp()+1e-9)continue;
    pending.emplace_back(src+age,s.truth_samples?s.truth_samples->at(src/5):forecast(*s.filter,src*.001,"quadratic"));
  }
  double D[4];
  for(int ms=s.now_ms;ms<=4000;++ms){
    const auto state=quad.getState();
    if(!state.x.allFinite())break;
    clearances(state.x,f,D);
    for(int j=0;j<4;++j)out.D[j]=std::min(out.D[j],D[j]);
    if(state.x.x()>.8||ms==4000)break;
    if(ms%5==0){
      pending.emplace_back(ms+age,State{ms*.001,state.x,state.v});
      while(!pending.empty()&&pending.front().first<=ms){filter.observe(pending.front().second);pending.pop_front();}
      if(filter.ready()){
        const auto pr=forecast(filter,ms*.001,"quadratic");
        ctrl.setPosition(pr.p);ctrl.setVelocity(pr.v);
        const double t=(ms-ms%10)*.001;
        Vec target=b.at(t);
        target.y()-=s.corrY/KX;target.z()-=s.corrZ/KXZ;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(KX,KX,KXZ),Vec(KV,KV,KVZ));
        const auto q=ctrl.getComputedOrientation();
        cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
    }
    const auto u=getControl(quad,cmd);
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    quad.step(.001);
  }
  return out;
}

// Filtered physics: average the last K delivered residuals against the
// reference (position and velocity), rebuild a smooth 300 ms history along the
// reference with that residual line, and feed it to a fresh KF10 predictor.
// The rollout then starts from this predictor instead of the noisy one.
// Mean position and velocity residual over the last K delivered samples.
void residual(const std::vector<State>& obs,size_t next,const Cubic& b,int K,Vec& rp,Vec& rv){
  rp.setZero();rv.setZero();
  for(int i=0;i<K;++i){const auto& z=obs.at(next-1-i);rp+=z.p-b.at(z.t);rv+=z.v-b.at(z.t,1);}
  rp/=K;rv/=K;
}
Predictor smoothFilter(const std::vector<State>& obs,size_t next,const Cubic& b,int K){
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
int filterK(){   // window chosen on training maps (select mode); env SIM3D_K overrides
  static const int k=std::getenv("SIM3D_K")?std::atoi(std::getenv("SIM3D_K")):SELECTED_K;
  return k;
}
const int SELECT_K[]={0,3,6,12,24,48};   // 0 = unfiltered (the original physics)

// ---------------------------------------------------------------- delays
std::map<int,std::pair<string,std::vector<int>>> readDelays(const string& path){
  std::ifstream in(path);
  if(!in)throw std::runtime_error("delays.csv");
  std::map<int,std::pair<string,std::vector<int>>> bank;
  string row;std::getline(in,row);
  while(std::getline(in,row)){
    std::replace(row.begin(),row.end(),',',' ');
    std::istringstream z(row);
    int seed,start;string prof,source;
    z>>seed>>prof>>source>>start;
    auto& e=bank[seed];e.first=prof;
    for(int j=0;j<800;++j){int v;z>>v;e.second.push_back(v);}
  }
  return bank;
}
int release(const std::vector<int>& times,int i,int delay,bool ramp){
  const int inc=ramp?(delay*std::clamp(i-120,0,100)+99)/100:(i>=120?delay:0);
  return times.at(i)+inc;
}

// ---------------------------------------------------------------- one flight
struct Spec {
  int seed; string profile,event,rule; int action=-1; int C=0;
  const std::vector<int>* schedule=nullptr;
  // check mode: constant known forces and compensation, constant delay, no noise
  bool check=false; double Fy=0,Fz=0; int delay=0;
};
struct Result {
  double D[4]={1e9,1e9,1e9,1e9};
  double ay=0,az=0,by=0,bz=0,p1y=NAN,p1z=NAN,p2y=NAN,p2z=NAN,m1y=NAN,m1z=NAN;
  double l1y=NAN,l1z=NAN,l2y=NAN,l2z=NAN,m2y=NAN,m2z=NAN;   // blend: learned (l) and physics (m) forecasts
  double wa1=NAN,wa2=NAN;                                  // blend: weights applied at the two stages
  int crosses=0,inside=0; double zmin=1e9,cross_ms=-1,ycross=NAN,zcross=NAN;
  Features x[2];
  double checkErr=0;   // check mode: max |rollout - truth| over the four clearances [m]
  double causalErrY=0,causalErrZ=0;   // check mode: |B_rollout - B_truth| from the causal belief [mm]
  std::vector<double> sel;            // select mode: (By, Bz) predictions for each K in SELECT_K
};

// ---------------------------------------------------------------- online arbiter
// Weight w_s on the learned forecast at stage s, estimated across flights by
// discounted least squares on hindsight errors, with n0 pseudo-flights at w0:
//   w_s = (S_dr + n0 m w0) / (S_dd + n0 m),  d = L - P,  r = y - P,  m = S_dd / N.
// shared = true: one weight from all components (version 1); else one per stage.
struct Arbiter {
  bool on=false,shared=false;double lam=.95,n0=10.,w0=.5;
  double Sdd[2]={0,0},Sdr[2]={0,0},N=0;
  double weight(int s)const{
    if(N<=0)return w0;
    const double m=Sdd[s]/N;
    return std::clamp((Sdr[s]+n0*m*w0)/std::max(Sdd[s]+n0*m,1e-12),0.,1.);
  }
  // components: 0 = 1y, 1 = 1z, 2 = 2y, 3 = 2z
  // Online deadband for the M-aware second vertical correction: tau = z * s, s^2 the discounted mean
  // squared error of the blended stage-2 vertical forecast, z = Phi^-1((1 + rho2) / 2); prior s0 at n0.
  double Srr=0,Nr=0,s0=7.5,zq=0;
  double tau2()const{return zq*std::sqrt((Srr+n0*s0*s0)/(Nr+n0));}
  void updateResidual(double r){Srr=lam*Srr+r*r;Nr=lam*Nr+1;}
  void update(const double L[4],const double P[4],const double y[4]){
    for(int s=0;s<2;++s){
      Sdd[s]*=lam;Sdr[s]*=lam;
      for(int k=0;k<4;++k)if(shared||k/2==s){const double d=L[k]-P[k];Sdd[s]+=d*d;Sdr[s]+=d*(y[k]-P[k]);}
    }
    N=lam*N+1;
  }
} arb;

// Soft threshold: sign(p) max(|p| - tau, 0).
inline double shrinkTo(double p,double tau){return p>tau?p-tau:p<-tau?p+tau:0.;}
// Deadbands (mm of B) for 1y, 1z, 2y, 2z: env SIM3D_DB (four comma-separated values) when on, else zero.
const double* deadband(bool on){
  static double zero[4]={0,0,0,0},tau[4]={0,0,0,0};
  static bool read=false;
  if(!on)return zero;
  if(!read){
    const char* e=std::getenv("SIM3D_DB");
    if(!e)throw std::runtime_error("hybrid_db needs SIM3D_DB");
    if(std::sscanf(e,"%lf,%lf,%lf,%lf",tau,tau+1,tau+2,tau+3)!=4)throw std::runtime_error("SIM3D_DB: four values");
    read=true;
  }
  return tau;
}

// M-aware vertical correction: env SIM3D_MAWARE=rho1,rho2 (M loss per mm of B change, stages 1, 2), else null.
const double* mAware(){
  static double rho[2]={0,0};static int state=-1;
  if(state<0){
    const char* e=std::getenv("SIM3D_MAWARE");
    state=e&&std::sscanf(e,"%lf,%lf",rho,rho+1)==2;
  }
  return state?rho:nullptr;
}

// Second vertical move request (mm) for forecast p2z (includes the first move's effect), first move az.
// Without SIM3D_MAWARE: full correction. With it: c2 = k + shrink(-p2 - k, tau2), k = -rho1 c1 / rho2.
double vertical2(double p2z,double az,double tau2){
  const double* mz=mAware();
  if(!mz)return -p2z/gain2z;
  const double c1=gain1z*az,k=-mz[0]*c1/mz[1];
  return (k+shrinkTo(-p2z-k,tau2))/gain2z;
}

Result fly(const Spec& sp,const Frame& truthFrame){
  Result res;
  const Frame seen0=perceived(truthFrame,sp.seed,0);   // the planner's preflight view (truth by default)
  const Points anchor=anchorPath(seen0);
  Points points=anchor;
  Cubic b{points},ref{anchor};
  const Axis ey=eventAxis(sp.seed,sp.event,0),ez=eventAxis(sp.seed,sp.event,1);
  const bool slowMotor=sp.seed>7456&&sp.seed<=7576;
  Quad quad;auto init=quad.getState();
  init.x=b.at(0);init.v=b.at(0,1);
  init.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/(4*quad.getPropellerThrustCoefficient())));
  quad.setState(init);quad.setExternalMoment(Vec::Zero());
  if(slowMotor&&!sp.check)quad.setMotorTimeConstant(.050);
  SO3Control ctrl;ctrl.setMass(MASS);
  Command cmd{};cmd.qw=1;cmd.force[2]=MASS*G;
  cmd.kR[0]=cmd.kR[1]=cmd.kR[2]=1.;cmd.kOm[0]=cmd.kOm[1]=.07;cmd.kOm[2]=.1;
  Predictor filter(mode("kf10"));
  LateralObserver latObs;VerticalObserver verObs;
  std::mt19937 noise(95000+sp.seed);std::normal_distribution<double> sample;
  std::vector<State> obs;std::vector<double> ages,cy,cz;
  size_t next=0;double corrY=0,corrZ=0;
  Vec last=init.x;
  double truthAfter[4]={1e9,1e9,1e9,1e9};
  Pred checkPred,causalPred;
  for(int ms=0;ms<=4000;++ms){
    double Fy,Fz;
    if(sp.check){Fy=sp.Fy;Fz=sp.Fz;}
    else{Fy=forceAt(ey,ms);Fz=forceAt(ez,ms);}
    quad.setExternalForce(Vec(0,Fy,Fz));
    const auto state=quad.getState();
    if(!state.x.allFinite())throw std::runtime_error("nonfinite");
    double D[4];clearances(state.x,truthFrame,D);
    for(int j=0;j<4;++j){res.D[j]=std::min(res.D[j],D[j]);if(ms>=1450)truthAfter[j]=std::min(truthAfter[j],D[j]);}
    res.zmin=std::min(res.zmin,state.x.z());
    if(last.x()<0&&state.x.x()>=0){
      ++res.crosses;
      const double u=-last.x()/(state.x.x()-last.x());
      const Vec c=last+u*(state.x-last);
      res.cross_ms=ms-1+u;res.ycross=c.y();res.zcross=c.z();
      const Frame& tf=truthFrame;
      res.inside+=(c.y()-tf.yp[0])*(c.y()-tf.yp[1])<0&&c.z()>tf.zb&&c.z()<tf.zt;
    }
    last=state.x;
    if(ms==4000)break;
    if(ms%5==0){
      State o{ms*.001,state.x,state.v};
      // Diagnostic only: SIM3D_NOISE=0 removes odometry noise (default keeps it).
      static const bool noisy=!(std::getenv("SIM3D_NOISE")&&std::string(std::getenv("SIM3D_NOISE"))=="0");
      if(!sp.check&&noisy)for(int j=0;j<3;++j){o.p[j]+=.002*sample(noise);o.v[j]+=.02*sample(noise);}
      obs.push_back(o);
      while(next<obs.size()&&(sp.check?int(5*next)+sp.delay:release(*sp.schedule,next,sp.C,slowMotor))<=ms){
        const auto& z=obs[next];
        filter.observe(z);latObs.observe(int(next),z.v.y(),z.v.norm());verObs.observe(int(next),z.v.z(),z.v.norm());
        ++next;
      }
      if(sp.check){corrY=sp.Fy;corrZ=sp.Fz;}
      else{corrY=latObs.update(ms/5,true,2);corrZ=verObs.update();}
      ages.push_back(next?ms-5.*(next-1):0.);cy.push_back(corrY);cz.push_back(corrZ);
      if(ms==1450||ms==1700){
        const int stage=ms==1700;
        if(next<61)throw std::logic_error("cold");
        const Frame f=perceived(truthFrame,sp.seed,stage+1);   // planner's current view of the gate
        // ---- features (delivered data, own commands, known geometry only)
        Features& x=res.x[stage];x.clear();
        const int n=ages.size();
        auto mean=[&](int k){double s=0;for(int i=n-k;i<n;++i)s+=ages[i];return s/k;};
        x={ages.back(),mean(40),mean(120),f.spare_y,f.spare_z,ref.at(2,1).x(),
           f.sign*(ref.at(2).y()-f.yc),ref.at(2).z()-f.zc,res.ay,res.az};
        for(double t:{1.,1.25,1.5,1.75,2.}){
          const Vec v=ref.at(t,1),a=ref.at(t,2);
          x.insert(x.end(),{f.sign*v.y(),f.sign*a.y(),v.z(),a.z(),a.x()});
        }
        for(int lag:{0,12,30,48}){
          Vec p=Vec::Zero(),v=Vec::Zero();const int k=lag?12:6;
          for(int i=0;i<k;++i){const auto& z=obs.at(next-1-lag-i);p+=(z.p-b.at(z.t))/k;v+=(z.v-b.at(z.t,1))/k;}
          x.insert(x.end(),{p.x(),f.sign*p.y(),p.z(),v.x(),f.sign*v.y(),v.z()});
        }
        for(int lag:{0,10,20,40,60})x.push_back(f.sign*cy.at(ms/5-lag));
        for(int lag:{0,10,20,40,60})x.push_back(cz.at(ms/5-lag));
        x.push_back(f.sign*latObs.update(ms/5,true,1));
        x.push_back(f.sign*latObs.update(ms/5,true,0));
        if(int(x.size())!=NF-1)throw std::logic_error("features");
        x.push_back(verObs.update());
        for(double& v:x)v=std::abs(v)<1e-9?0.:double(float(v));
        // ---- physics snapshot
        Snapshot snap{&filter,&cmd,ms,corrY,corrZ,mean(40)};
        if(sp.check&&stage==0){
          auto truth=quad.getState();
          snap.truth_state=&truth;snap.truth_samples=&obs;snap.age_ms=sp.delay;
          checkPred=rollout(snap,points,f);
          snap.truth_state=nullptr;snap.truth_samples=nullptr;
          causalPred=rollout(snap,points,f);
        }
        const string& r=sp.rule;
        auto physics=[&](double& py,double& pz){Pred p=rollout(snap,points,f);py=biasY(p.D);pz=biasZ(p.D);};
        auto filtered=[&](int K,double& py,double& pz){
          if(K==0){physics(py,pz);return;}
          const Predictor sm=smoothFilter(obs,next,b,K);
          Snapshot s2=snap;s2.filter=&sm;
          Pred p=rollout(s2,points,f);py=biasY(p.D);pz=biasZ(p.D);
        };
        // Residual force: at equilibrium m*(kx*e + kv*e') balances the uncompensated force.
        auto withNet=[&](int K,double lam,double& py,double& pz){
          Vec rp,rv;residual(obs,next,b,K,rp,rv);
          const Predictor sm=smoothFilter(obs,next,b,K);
          Snapshot s2=snap;s2.filter=&sm;
          s2.netY=lam*MASS*(KX*rp.y()+KV*rv.y());s2.netZ=lam*MASS*(KXZ*rp.z()+KVZ*rv.z());
          Pred p=rollout(s2,points,f);py=biasY(p.D);pz=biasZ(p.D);
        };
        if(r=="select"&&stage==0){
          for(int K:SELECT_K){double py,pz;filtered(K,py,pz);res.sel.push_back(py);res.sel.push_back(pz);}
          for(int K:{6,12,24})for(double lam:{.5,1.}){double py,pz;withNet(K,lam,py,pz);res.sel.push_back(py);res.sel.push_back(pz);}
        }
        if(stage==0&&(r=="center"||r=="model"||r=="model_twice"))physics(res.m1y,res.m1z);
        if(stage==0&&(r=="modelf"||r=="modelf_twice"||r=="modelf_twice_m"||r=="blend"))filtered(filterK(),res.m1y,res.m1z);
        if(r=="probe"){
          // Fixed vertical moves (mm of control-point shift): env SIM3D_PROBE=az,bz (diagnostic).
          static double pz[2]={0,0};static bool rd=false;
          if(!rd){const char* e=std::getenv("SIM3D_PROBE");if(!e||std::sscanf(e,"%lf,%lf",pz,pz+1)!=2)throw std::runtime_error("probe needs SIM3D_PROBE=az,bz");rd=true;}
          if(stage==0)res.az=apply3(points,f,0,1,pz[0]);else res.bz=apply3(points,f,1,1,pz[1]);
        }
        if(r=="train"){
          const int a=sp.action;
          if(stage==0&&(a==1||a==2))res.ay=apply3(points,f,0,0,a==1?45.:-45.);
          // SIM3D_TRAIN_ZMAG scales the vertical probes (default 1; diagnostic of M loss vs size).
          static const double zmag=std::getenv("SIM3D_TRAIN_ZMAG")?std::stod(std::getenv("SIM3D_TRAIN_ZMAG")):1.;
          if(stage==0&&(a==3||a==4))res.az=apply3(points,f,0,1,zmag*(a==3?45.:-45.));
          if(stage==1&&(a==5||a==6))res.by=apply3(points,f,1,0,a==5?100.:-100.);
          if(stage==1&&(a==7||a==8))res.bz=apply3(points,f,1,1,zmag*(a==7?100.:-100.));
        }
#ifdef HAVE_MODELS
        else if(r=="once"||r=="twice"||r=="twice_y"||r=="twice_z1"){
          // twice_y: no vertical correction; twice_z1: vertical correction at 1.45 s only.
          const bool vert1=r!="twice_y",vert2=r=="twice";
          if(stage==0){
            res.p1y=linear(f1y,x);res.p1z=linear(f1z,x);
            res.ay=apply3(points,f,0,0,-res.p1y/gain1y);
            if(vert1)res.az=apply3(points,f,0,1,-res.p1z/gain1z);
          }else if(r!="once"){
            res.p2y=linear(f2y,x)+gain1y*res.ay;res.p2z=linear(f2z,x)+gain1z*res.az;
            res.by=apply3(points,f,1,0,-res.p2y/gain2y);
            if(vert2)res.bz=apply3(points,f,1,1,-res.p2z/gain2z);
          }
        }else if(r=="hybrid"||r=="hybrid_db"){
          // twice + exact geometric term: anchor imbalance under the current gate
          // estimate minus that under the preflight estimate (0 if the estimate is unchanged).
          double gy=0,gz=0;
          if(perceptionFamily()){
            const auto now=referenceImbalance(anchor,f),pre=referenceImbalance(anchor,seen0);
            gy=now.first-pre.first;gz=now.second-pre.second;
          }
          // hybrid_db: correct only the part of each forecast beyond a deadband tau (mm of B), because a
          // correction also lowers the mean clearance M (strongly on the bars). env SIM3D_DB=t1y,t1z,t2y,t2z.
          const double* tau=deadband(r=="hybrid_db");
          if(stage==0){
            res.p1y=linear(f1y,x)+gy;res.p1z=linear(f1z,x)+gz;
            res.ay=apply3(points,f,0,0,-shrinkTo(res.p1y,tau[0])/gain1y);
            res.az=apply3(points,f,0,1,-shrinkTo(res.p1z,tau[1])/gain1z);
          }else{
            res.p2y=linear(f2y,x)+gain1y*res.ay+gy;res.p2z=linear(f2z,x)+gain1z*res.az+gz;
            res.by=apply3(points,f,1,0,-shrinkTo(res.p2y,tau[2])/gain2y);
            // M-aware second vertical correction (env SIM3D_MAWARE). With c1, c2 the B changes of the two
            // vertical corrections, the bars' mean clearance changes by about -|rho1 c1 + rho2 c2| (both
            // move the aircraft while it is under the bar). Maximizing E[-|rho1 c1 + rho2 c2| - |p2 + c2 + e|],
            // e ~ N(0, s^2), gives c2 = k + shrink(-p2 - k, tau2), k = -rho1 c1 / rho2 (the move that
            // restores M), tau2 = s Phi^-1((1 + rho2) / 2).
            if(r=="hybrid_db"&&mAware())res.bz=apply3(points,f,1,1,vertical2(res.p2z,res.az,tau[3]));
            else res.bz=apply3(points,f,1,1,-shrinkTo(res.p2z,tau[3])/gain2z);
          }
        }else if(r=="blend"){
          // Convex blend of the hybrid forecast (l) and the filtered physics forecast (m),
          // same weight w (env SIM3D_W) on both axes and both stages. w=1 is hybrid, w=0 modelf_twice.
          // Per-stage weights: SIM3D_W1 / SIM3D_W2 override SIM3D_W for stage 1 / 2.
          auto weight=[](const char* own){
            const char* e=std::getenv(own);
            if(!e)e=std::getenv("SIM3D_W");
            if(!e)throw std::runtime_error("blend needs SIM3D_W");
            return std::stod(e);
          };
          double w;
          if(arb.on)w=arb.weight(stage);            // online arbiter (arb mode)
          else{
            static const double w1=weight("SIM3D_W1"),w2=weight("SIM3D_W2");
            w=stage?w2:w1;
          }
          (stage?res.wa2:res.wa1)=w;
          double gy=0,gz=0;
          if(perceptionFamily()){
            const auto now=referenceImbalance(anchor,f),pre=referenceImbalance(anchor,seen0);
            gy=now.first-pre.first;gz=now.second-pre.second;
          }
          if(stage==0){
            res.l1y=linear(f1y,x)+gy;res.l1z=linear(f1z,x)+gz;
            res.p1y=w*res.l1y+(1.-w)*res.m1y;res.p1z=w*res.l1z+(1.-w)*res.m1z;
            res.ay=apply3(points,f,0,0,-res.p1y/gain1y);
            res.az=apply3(points,f,0,1,-res.p1z/gain1z);
          }else{
            res.l2y=linear(f2y,x)+gain1y*res.ay+gy;res.l2z=linear(f2z,x)+gain1z*res.az+gz;
            filtered(filterK(),res.m2y,res.m2z);
            res.p2y=w*res.l2y+(1.-w)*res.m2y;res.p2z=w*res.l2z+(1.-w)*res.m2z;
            res.by=apply3(points,f,1,0,-res.p2y/gain2y);
            const double tau2=!mAware()?0.:arb.on?arb.tau2():deadband(true)[3];
            res.bz=apply3(points,f,1,1,vertical2(res.p2z,res.az,tau2));   // = -p2z/gain2z unless SIM3D_MAWARE
          }
        }else if(r=="modelf"||r=="modelf_twice"||r=="modelf_twice_m"){
          // modelf_twice_m: second vertical correction M-aware (needs SIM3D_MAWARE and SIM3D_DB).
          if(stage==0){
            res.p1y=res.m1y;res.p1z=res.m1z;
            res.ay=apply3(points,f,0,0,-res.p1y/gain1y);
            res.az=apply3(points,f,0,1,-res.p1z/gain1z);
          }else if(r!="modelf"){
            filtered(filterK(),res.p2y,res.p2z);
            res.by=apply3(points,f,1,0,-res.p2y/gain2y);
            if(r=="modelf_twice_m"){
              if(!mAware())throw std::runtime_error("modelf_twice_m needs SIM3D_MAWARE");
              res.bz=apply3(points,f,1,1,vertical2(res.p2z,res.az,deadband(true)[3]));
            }else res.bz=apply3(points,f,1,1,-res.p2z/gain2z);
          }
        }else if(r=="model"||r=="model_twice"){
          if(stage==0){
            res.p1y=res.m1y;res.p1z=res.m1z;
            res.ay=apply3(points,f,0,0,-res.p1y/gain1y);
            res.az=apply3(points,f,0,1,-res.p1z/gain1z);
          }else if(r=="model_twice"){
            physics(res.p2y,res.p2z);
            res.by=apply3(points,f,1,0,-res.p2y/gain2y);
            res.bz=apply3(points,f,1,1,-res.p2z/gain2z);
          }
        }
#endif
        else if(r!="center"&&r!="check"&&r!="select"&&r!="probe")throw std::logic_error("unknown rule "+r);
      }
      if(filter.ready()){
        const auto pr=forecast(filter,ms*.001,"quadratic");
        ctrl.setPosition(pr.p);ctrl.setVelocity(pr.v);
        const double t=(ms-ms%10)*.001;
        Vec target=b.at(t);
        target.y()-=corrY/KX;target.z()-=corrZ/KXZ;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(KX,KX,KXZ),Vec(KV,KV,KVZ));
        const auto q=ctrl.getComputedOrientation();
        cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
    }
    const auto u=getControl(quad,cmd);
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    latObs.command(cmd.force[1],ms+1);verObs.command(cmd.force[2],ms+1);
    quad.step(.001);
  }
  if(sp.check){
    for(int j=0;j<4;++j)res.checkErr=std::max(res.checkErr,std::abs(checkPred.D[j]-truthAfter[j]));
    res.causalErrY=std::abs(biasY(causalPred.D)-biasY(truthAfter));
    res.causalErrZ=std::abs(biasZ(causalPred.D)-biasZ(truthAfter));
  }
  return res;
}

// ---------------------------------------------------------------- main
void header(std::ostream& o){
  o<<"seed,profile,event,C,rule,action,ay,az,by,bz,p1y,p1z,p2y,p2z,m1y,m1z,d0,d1,dbot,dtop,"
     "crosses,inside,zmin,cross_ms,ycross,zcross,speed,spare_y,spare_z,l1y,l1z,l2y,l2z,m2y,m2z,wa1,wa2";
  for(int k:{1,2})for(int j=0;j<NF;++j)o<<",s"<<k<<"_"<<j;
  o<<'\n';
}
void row(std::ostream& o,const Spec& s,const Frame& f,const Result& r){
  o<<s.seed<<','<<s.profile<<','<<s.event<<','<<s.C<<','<<s.rule<<','<<s.action<<','
   <<r.ay<<','<<r.az<<','<<r.by<<','<<r.bz<<','<<r.p1y<<','<<r.p1z<<','<<r.p2y<<','<<r.p2z<<','
   <<r.m1y<<','<<r.m1z<<','<<r.D[0]<<','<<r.D[1]<<','<<r.D[2]<<','<<r.D[3]<<','
   <<r.crosses<<','<<r.inside<<','<<r.zmin<<','<<r.cross_ms<<','<<r.ycross<<','<<r.zcross<<','
   <<f.speed<<','<<f.spare_y<<','<<f.spare_z<<','<<r.l1y<<','<<r.l1z<<','<<r.l2y<<','<<r.l2z<<','<<r.m2y<<','<<r.m2z<<','<<r.wa1<<','<<r.wa2;
  for(const auto& x:r.x)for(double v:x)o<<','<<v;
  o<<'\n';
}
int main(int argc,char** argv){
  if(argc<2)return 2;
  const string mode=argv[1];
  if(mode=="check"){
    // Exact-start test: constant known forces, constant delay, no noise, nominal motors.
    double worst=0;int n=0,skipped=0;
    std::map<int,std::pair<double,double>> causal;   // delay -> summed |error| y, z
    for(int seed=7217;seed<7247;++seed)for(int delay:{0,50,100})for(double fy:{-.25,0.,.25})for(double fz:{-.2,.2}){
      const Frame f=makeFrame(seed);
      if(!valid3(anchorPath(f),f)){++skipped;continue;}
      Spec s;s.seed=seed;s.event="steady";s.rule="check";s.check=true;s.Fy=fy;s.Fz=fz;s.delay=delay;
      const auto r=fly(s,f);
      worst=std::max(worst,r.checkErr);++n;
      causal[delay].first+=r.causalErrY;causal[delay].second+=r.causalErrZ;
    }
    std::printf("check cases %d (skipped %d invalid anchors), exact-start worst error %.9f mm\n",n,skipped,1e3*worst);
    for(auto& [d,e]:causal)std::printf("  causal belief, delay %3d ms: mean |B error| y %.3f mm, z %.3f mm\n",d,e.first/(n/3.),e.second/(n/3.));
    return worst>1e-5;
  }
  if(mode=="arb"){
    // Online arbiter over a flight sequence: build/sim3d arb <sequence.csv> <out.csv>
    // sequence rows: family,seed,event (family "none" = in-distribution), flown in order.
    // env SIM3D_ARB_LAM, SIM3D_ARB_N0 (prior pseudo-flights at w = 0.5), SIM3D_ARB_SHARED=1 (version 1).
#ifndef HAVE_MODELS
    throw std::logic_error("arb needs models3d.inc");
#endif
    if(argc!=4)return 2;
    arb.on=true;
    if(const char* e=std::getenv("SIM3D_ARB_LAM"))arb.lam=std::stod(e);
    if(const char* e=std::getenv("SIM3D_ARB_N0"))arb.n0=std::stod(e);
    arb.shared=std::getenv("SIM3D_ARB_SHARED")&&string(std::getenv("SIM3D_ARB_SHARED"))=="1";
    if(const double* mz=mAware()){
      // z = Phi^-1((1 + rho2) / 2) by bisection on erfc
      const double pr=(1.+mz[1])/2.;double lo=0,hi=6;
      for(int i=0;i<60;++i){const double m=(lo+hi)/2;(0.5*std::erfc(-m/std::sqrt(2.))<pr?lo:hi)=m;}
      arb.zq=(lo+hi)/2;
      if(const char* e=std::getenv("SIM3D_ARB_S0"))arb.s0=std::stod(e);
      std::fprintf(stderr,"M-aware: rho %g %g, z %.4f, s0 %g\n",mz[0],mz[1],arb.zq,arb.s0);
    }
    std::mt19937 targetGen(424242);
    const double yNoise=std::getenv("SIM3D_ARB_YNOISE")?std::stod(std::getenv("SIM3D_ARB_YNOISE")):0.,
                 yBias=std::getenv("SIM3D_ARB_YBIAS")?std::stod(std::getenv("SIM3D_ARB_YBIAS")):0.;
    std::fprintf(stderr,"arbiter lam=%g n0=%g shared=%d K=%d ynoise=%g ybias=%g\n",arb.lam,arb.n0,int(arb.shared),filterK(),yNoise,yBias);
    const auto bank=readDelays("../recenter/results/delays.csv");
    std::ifstream in(argv[2]);std::ofstream out(argv[3]);out<<std::setprecision(10);
    out<<"t,family,";header(out);
    const double nom[4]={KX,KV,KXZ,KVZ};
    string line;int t=0;
    while(std::getline(in,line)){
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream z(line);string fam,ev;int seed;
      if(!(z>>fam>>seed>>ev))continue;
      familySlot()=fam=="none"?"":fam;
      if(family()=="soft"){KX=4.0;KV=2.8;KXZ=4.4;KVZ=2.9;}else{KX=nom[0];KV=nom[1];KXZ=nom[2];KVZ=nom[3];}
      const Frame f=makeFrame(seed);
      const Frame seen=perceived(f,seed,0);
      if(!valid3(anchorPath(seen),seen))throw std::runtime_error("sequence contains an infeasible map");
      const auto& d=bank.at(seed);
      Spec s;s.seed=seed;s.profile=d.first;s.event=ev;s.rule="blend";s.C=50*((seed-7001)%3);s.schedule=&d.second;
      const Result r=fly(s,f);
      // Post-pass measurement error of the gate (mm of B, per axis; env SIM3D_ARB_YNOISE = sd,
      // SIM3D_ARB_YBIAS = offset): B moves one-for-one with the gate's position error.
      double By=biasY(r.D)+yBias,Bz=biasZ(r.D)+yBias;
      if(yNoise>0){By+=yNoise*std::normal_distribution<double>(0.,1.)(targetGen);Bz+=yNoise*std::normal_distribution<double>(0.,1.)(targetGen);}
      const double y[4]={By-gain2y*r.by-gain1y*r.ay,Bz-gain2z*r.bz-gain1z*r.az,By-gain2y*r.by,Bz-gain2z*r.bz};
      const double L[4]={r.l1y,r.l1z,r.l2y,r.l2z},P[4]={r.m1y,r.m1z,r.m2y,r.m2z};
      arb.update(L,P,y);
      if(mAware())arb.updateResidual(y[3]-(r.wa2*r.l2z+(1.-r.wa2)*r.m2z));
      out<<t++<<','<<fam<<',';row(out,s,f,r);
    }
    return 0;
  }
  if(argc!=5)return 2;
  const int first=std::stoi(argv[2]),lastSeed=std::stoi(argv[3]);
  std::ofstream out(argv[4]);
  out<<std::setprecision(10);
  header(out);
  const auto bank=readDelays("../recenter/results/delays.csv");
  if(family()=="soft"){KX=4.0;KV=2.8;KXZ=4.4;KVZ=2.9;}   // slower loops, damping ratio ~0.7
  if(!family().empty())std::fprintf(stderr,"SIM3D_OOD=%s KX=%g KV=%g KXZ=%g KVZ=%g\n",family().c_str(),KX,KV,KXZ,KVZ);
  std::vector<string> rules=mode=="train"?std::vector<string>{"train"}
                           :mode=="select"?std::vector<string>{"select"}
                           :mode=="filtered"?std::vector<string>{"modelf","modelf_twice"}
                           :mode=="ood"?std::vector<string>{"center","once","twice","hybrid","model_twice","modelf","modelf_twice"}
                           :mode=="variants"?std::vector<string>{"center","twice","twice_y","twice_z1"}
                           :mode=="blend"?std::vector<string>{"blend"}
                           :mode=="deadband"?std::vector<string>{"hybrid_db"}
                           :mode=="deadband_physics"?std::vector<string>{"modelf_twice_m"}
                           :mode=="probe"?std::vector<string>{"probe"}
                           :std::vector<string>{"center","once","twice","model","model_twice"};
  if(mode=="select"){
    out.close();out.open(argv[4]);out<<std::setprecision(10);
    out<<"seed,event,d0,d1,dbot,dtop";
    for(int K:SELECT_K)out<<",y"<<K<<",z"<<K;
    for(int K:{6,12,24})for(int l:{50,100})out<<",ny"<<K<<"_"<<l<<",nz"<<K<<"_"<<l;
    out<<'\n';
  }else if(mode=="filtered")std::fprintf(stderr,"filtered physics K=%d\n",filterK());
#ifndef HAVE_MODELS
  if(mode=="test"||mode=="filtered"||mode=="ood"||mode=="variants"||mode=="blend"||mode=="deadband"||mode=="deadband_physics")throw std::logic_error("this mode needs models3d.inc");
#endif
  for(int seed=first;seed<=lastSeed;++seed){
    const Frame f=makeFrame(seed);
    {
      const Frame seen=perceived(f,seed,0);
      if(!valid3(anchorPath(seen),seen)){std::fprintf(stderr,"skip %d (anchor infeasible for the seen gate)\n",seed);continue;}
    }
    const auto& d=bank.at(seed);
    for(const char* ev:{"steady","flip","quiet","onset","stop","other"})for(const auto& r:rules){
      const int actions=r=="train"?9:1;
      for(int a=0;a<actions;++a){
        Spec s;s.seed=seed;s.profile=d.first;s.event=ev;s.rule=r;s.action=r=="train"?a:-1;
        s.C=50*((seed-7001)%3);s.schedule=&d.second;
        const Result res=fly(s,f);
        if(mode=="select"){
          out<<seed<<','<<ev<<','<<res.D[0]<<','<<res.D[1]<<','<<res.D[2]<<','<<res.D[3];
          for(double v:res.sel)out<<','<<v;
          out<<'\n';
        }else row(out,s,f,res);
      }
    }
  }
}
