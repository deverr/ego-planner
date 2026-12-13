// Matched EGO single-gate simulation. Online decisions receive delivered measurements only.
#include "planner.h"
using namespace recenter;
#include "../age/bench.h"
#include <quadrotor_simulator/Quadrotor.h>
#include <so3_control/SO3Control.h>
#include <uav_utils/geometry_utils.h>
#include "mixer.inc"
#include <fstream>
#include <sstream>
#include <map>
using namespace clearance;
using Quad=QuadrotorSimulator::Quadrotor;
constexpr int fork_ms=1500;
using Schedules=std::map<int,std::map<string,std::vector<int>>>;
#include "observer.h"
std::ofstream data,maps,trace;
#ifdef SCREEN
std::ofstream launches;
double minimum_mm;
#endif
Schedules read(const string& path){
  std::ifstream in(path);
  Schedules plans;
  string row;std::getline(in,row);
  while(std::getline(in,row)){
    std::replace(row.begin(),row.end(),',',' ');
    std::istringstream f(row);
    int s,i;string p,source;
    f>>s>>p>>source>>i;
    auto& seq=plans[s][p];
    for(int j=0;j<800;++j){
      int x;
      if(!(f>>x)||x<5*j||(j&&x<seq.back()))throw std::runtime_error("bad queue");
      seq.push_back(x);
    }
  }
  return plans;
}
double fraction(const Vec& p,const Vec& q,const Vec& c){
  Eigen::Vector2d v=(q-p).head<2>(),r=(p-c).head<2>();
  double u=std::max(0.,std::min(1.,-r.dot(v)/std::max(v.squaredNorm(),1.e-24)));
  return u;
}
int switchAt(int seed){
  std::mt19937 rng(991200+seed);
  return std::uniform_int_distribution<int>(seed>7456&&seed<=7576?1050:1260,seed>7456&&seed<=7576?1450:1580)(rng);
}
double magnitude(int seed){
  std::mt19937 rng(711313+seed);
  return seed>=5381?std::uniform_real_distribution<double>(.13,.31)(rng):.22;
}


int release(const std::vector<int>& times,int i,int delay,bool ramp){
  int inc=ramp?(delay*std::clamp(i-120,0,100)+99)/100:(i>=120?delay:0);
  return times.at(i)+inc;
}
#include "../links/horizon.h"
// Controller telemetry at the cutoff and past source-time measurements only.
Features sense(int ms,int next,const std::vector<State>& obs,const std::vector<double>& ages,
               const std::vector<double>& corrections,LateralObserver& estimator,
               const Points& path,const Points& anchor,const Gate& g,double a){
  if(next<61)throw std::logic_error("insufficient history");
  double sign=direction(g);
  Cubic b{path},ref{anchor};
  Features f={ages.back(),std::accumulate(ages.end()-40,ages.end(),0.)/40.,
    std::accumulate(ages.end()-120,ages.end(),0.)/120.,
    width(g),plane(anchor),ref.at(2,1).x(),sign*ref.at(2).y(),a};
  for(double t:{1.,1.25,1.5,1.75,2.}){
    f.push_back(sign*ref.at(t,1).y());
    f.push_back(sign*ref.at(t,2).y());
    f.push_back(ref.at(t,2).x());
  }
  for(int lag:{0,12,30,48}){
    Vec p=Vec::Zero(),v=Vec::Zero();
    int n=lag?12:6;
    for(int i=0;i<n;++i){
      auto& z=obs.at(next-1-lag-i);
      p+=(z.p-b.at(z.t))/n;
      v+=(z.v-b.at(z.t,1))/n;
    }
    f.insert(f.end(),{p.x(),sign*p.y(),v.x(),sign*v.y()});
  }
  for(int lag:{0,10,20,40,60})f.push_back(sign*corrections.at(ms/5-lag));
  for(int k:{1,0})f.push_back(sign*estimator.update(ms/5,true,k));
  if(f.size()!=46)throw std::logic_error("features");
  return f;
}
int fly(int seed,const string& arm,const string& prof,const std::vector<int>& schedule,
         const Gate& gate,int index,const Pool& pool,const string& event,int control,const string& rule){
  const Points& anchor=pool.at(middle(pool));
  Points points=anchor;
  Decision plan;
  plan.id=middle(pool);
  Features x[2];
  std::vector<double> ages,corrections;
  Vec truth=Vec::Zero();
  Cubic b{points};
  Quad quad;auto initial=quad.getState();
  initial.x=b.at(0);initial.v=b.at(0,1);
  initial.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/(4*quad.getPropellerThrustCoefficient())));
  quad.setState(initial);
  quad.setExternalMoment(Vec::Zero());
  if(seed>7456&&seed<=7576)quad.setMotorTimeConstant(.050);
  bool pos=seed>=3701?(std::mt19937(753100+seed)()&1):(seed%2);
  const int change=switchAt(seed);

  const double w=(pos?1.:-1.)*magnitude(seed);
  const double before=(event=="quiet"||event=="onset"||event=="other")?0:w;
  const double after=(event=="quiet"||event=="stop")?0:((event=="flip"||event=="other")?-w:w);
  quad.setExternalForce(Vec(0,before,0));
  LateralObserver estimator;
  double correction=0;
  SO3Control ctrl;ctrl.setMass(.98);
  Command cmd{};cmd.qw=1;cmd.force[2]=.98*9.81;
  cmd.kR[0]=cmd.kR[1]=cmd.kR[2]=1.;
  cmd.kOm[0]=cmd.kOm[1]=.07;cmd.kOm[2]=.1;
  Predictor filter(mode(arm));
  std::mt19937 noise(95000+seed);
  std::normal_distribution<double> sample;
  std::vector<State> obs;
  size_t next=0;
  Vec last=initial.x;
  double actual[2]={1.e9,1.e9},closest[2]={},prefix=1.e9,minz=1.e9;
  Vec nearest[2];
  double err2=0;
  int crosses=0,inside=0;double cross_ms=-1;


  for(int ms=0;ms<=4000;++ms){
    if(ms==change)quad.setExternalForce(Vec(0,after,0));
    auto state=quad.getState();
    if(!state.x.allFinite())throw std::runtime_error("nonfinite");
    if((last.x()<0)!=(state.x.x()<0)){
      ++crosses;cross_ms=ms-1-last.x()/(state.x.x()-last.x());
      double y=last.y()-last.x()*(state.x.y()-last.y())/(state.x.x()-last.x());
      inside+=state.x.x()>=0 && (y-gate[0].center.y())*(y-gate[1].center.y())<0;
    }
    minz=std::min(minz,state.x.z());
    for(int side=0;side<2;++side){
      auto& c=gate[side];

      double u=fraction(last,state.x,c.center);
      Vec point=last+u*(state.x-last);
      double g=(point-c.center).head<2>().norm()-body-c.radius;
      if(ms<=fork_ms)prefix=std::min(prefix,g);
      if(g<actual[side]){actual[side]=g;closest[side]=(ms==0?0:ms-1+u);nearest[side]=point;}
    }
    last=state.x;
    if(ms==4000)break;
    if(ms%5==0){
      State s{ms*.001,state.x,state.v};
      for(int j=0;j<3;++j){s.p[j]+=.002*sample(noise);s.v[j]+=.02*sample(noise);}
      obs.push_back(s);
      while(next<obs.size() && release(schedule,next,control,seed>7456&&seed<=7576)<=ms){
        const auto& o=obs[next];
        filter.observe(o);
        estimator.observe(int(next),o.v.y(),o.v.norm());
        ++next;
      }
      correction=estimator.update(ms/5,true,2);
      ages.push_back(next?ms-5.*(next-1):0.);
      corrections.push_back(correction);
      if(ms==1450||ms==1700){
        int stage=ms==1700;
        if(stage==0)truth=state.x;
        Points old=points;
        auto start=std::chrono::steady_clock::now();
        x[stage]=sense(ms,next,obs,ages,corrections,estimator,points,anchor,gate,plan.a);
#ifdef LIVE
        canonical(x[stage]);
        decide(rule,stage,x[stage],gate,pool,points,plan);
#else
        if(stage==0 && index<7){
          points=pool.at(index);
          plan.id=index;
          plan.a=direction(gate)*1000.*(points(1,9)-anchor(1,9))/.6;
        }
        if(stage==1 && index>=7)plan.b=apply(points,gate,1,index==7?100.:-100.);
#endif
        double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
        (stage?plan.us2:plan.us1)=us;
        check(old,points,gate,stage);
      }
      if(filter.ready()){
        const auto pred=forecast(filter,ms*.001,"quadratic");
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        const double t=(ms-ms%10)*.001;
        Vec target=b.at(t);
        target.y()-=correction/5.7;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(5.7,5.7,6.2),Vec(3.4,3.4,4.));
        const auto q=ctrl.getComputedOrientation();
        cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
      err2+=(state.x-b.at(ms*.001)).head<2>().squaredNorm();
    }
    const auto u=getControl(quad,cmd);
    for(double rpm:u.rpm)if(!std::isfinite(rpm))throw std::runtime_error("invalid control");
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    estimator.command(cmd.force[1],ms+1);
    quad.step(.001);
  }
  data<<seed<<','<<prof<<','<<event<<','<<control<<','<<rule<<','<<index<<','<<plan.id<<','
      <<plan.a<<','<<plan.b<<','<<plan.bias1<<','<<plan.bias2<<','<<plan.us1<<','<<plan.us2<<','
      <<actual[0]<<','<<actual[1]<<','<<cross_ms<<','<<crosses<<','<<inside<<','<<prefix<<','<<minz
      <<','<<truth.x()<<','<<truth.y()<<','<<std::sqrt(err2/800)<<','<<gap(b,gate[0])<<','<<gap(b,gate[1]);
  for(auto& f:x)for(double z:f)data<<','<<z;
  data<<'\n';
  return index;
}
void task(int seed,const std::map<string,std::vector<int>>& profiles){
  std::mt19937 gen(79999+seed);
  std::uniform_real_distribution<double> u(0.,1.);
  double speed=2.25+.95*u(gen),sign=u(gen)<.5?1:-1;
  double r=.22+.19*u(gen),s=.24+.15*u(gen);
  double y=sign*(.26+.27*u(gen)),spare=.025+.08*u(gen);
  Gate gate{{{Vec(0,y,2.),r},{Vec(0,y-sign*(2*body+r+s+spare),2.),s}}};
  Points q(3,knots+3),ego;
  for(int i=0;i<q.cols();++i)q.col(i)=Vec(speed*((i-1)*knot-2.),0.,2.);
  bool ok=rebound(q,gate,ego,0);
  Pick base;
  if(ok)base=choose(q,ego,gate,Query{"raw","zero",0.,0.});
  Pool pool;
  if(base.accepted)pool=lateRoutes(base.q,gate);
  Points source=base.accepted?base.q:q;
  const int primary=pool.size();
  if(seed>=3701 && pool.empty()){
    // Before flight only. Leave the first/last three control points untouched.
    Points guide=q;
    double center=y-sign*(body+r+spare*.5);
    for(int i=3;i<16;++i){
      double z=std::min(1.,std::min(i-2,16-i)/6.);
      guide(1,i)=center*z*z*z*(10+z*(-15+6*z));
    }
    source=guide;
    pool=lateRoutes(guide,gate);
  }
  // The inherited brake tail moves CP20, which changes the terminal state at 5 s.
  // Restore the last three knots, leaving the executed [0,4] s unchanged.
  for(auto& item:pool)if(item.first>=4){
    auto& qslow=item.second;
    qslow(0,19)=source(0,19)-.16;
    qslow(0,20)=source(0,20);
    if(!valid(qslow,gate))throw std::logic_error("brake tail");
  }
  int count=pool.size();
  for(const auto& p:pool){
    Cubic b{p.second};
    for(int j=0;j<2;++j){
      auto col=gate[j];
      double t=b.closest(col);
      Vec n=col.center-b.at(t);
      trace<<seed<<','<<p.first<<','<<j<<','<<n.norm()-body-col.radius<<','<<t
           <<','<<n.normalized().x()<<','<<n.normalized().y()<<','<<b.at(t,1).norm();
      for(int k=0;k<5;++k){
        Vec a=b.at(t-.25*k,2);
        trace<<','<<a.x()<<','<<a.y();
      }
      trace<<'\n';
    }
  }
  if(pool.empty())throw std::logic_error("empty action set");
  const int c=((seed-7001)%3)*50;
#ifdef SCREEN
  const bool go=admit(gate,minimum_mm);
  launches<<seed<<','<<width(gate)*500<<','<<go<<'\n';
  if(go)
#endif
  for(const auto& d:profiles)for(auto event:{"steady","flip","quiet","onset","stop","other"}){
#ifdef LIVE
#ifdef SCREEN
    for(auto rule:{"twice"})
#else
    for(auto rule:{"fixed","tree","fasttree","center","once","twice"})
#endif
      fly(seed,"kf10",d.first,d.second,gate,-1,pool,event,c,rule);
#else
    for(auto& p:pool)fly(seed,"kf10",d.first,d.second,gate,p.first,pool,event,c,"train");
    for(int id:{7,8})fly(seed,"kf10",d.first,d.second,gate,id,pool,event,c,"train");
#endif
  }
  maps<<seed<<','<<speed<<','<<y<<','<<r<<','<<gate[1].center.y()<<','<<s<<','<<spare<<','<<ok<<','<<base.accepted<<','<<count;
  if(seed>=3701)maps<<','<<primary<<','<<((std::mt19937(753100+seed)()&1)?1:-1);
  maps<<','<<switchAt(seed)<<','<<magnitude(seed)<<'\n';
}
int main(int argc,char** argv){
#ifdef SCREEN
  if(argc!=6)return 2;
  minimum_mm=std::stod(argv[5]);
  launches.open(string(argv[3])+"/launches.csv");
  if(!launches)return 6;
  launches<<std::setprecision(13)<<"seed,half,go\n";
#else
  if(argc!=5)return 2;
#endif
  auto bank=read(argv[4]);string dir=argv[3];
  int begin=std::stoi(argv[1]),end=std::stoi(argv[2]);
  data.open(dir+"/samples.csv");maps.open(dir+"/maps.csv");
  if(!data||!maps)return 3;
  trace.open(dir+"/routes.csv");
  if(!trace)return 4;
  trace<<std::setprecision(13)<<"seed,action,side,gap,time,nx,ny,speed,ax0,ay0,ax1,ay1,ax2,ay2,ax3,ay3,ax4,ay4\n";
  startEgo(argc,argv);
  data<<std::setprecision(13)<<"seed,profile,event,C,rule,action,id,a,b,bias1,bias2,us1,us2,g0,g1,cross_ms,crosses,inside,prefix,zmin,x1450,y1450,rmse,ref0,ref1";
  for(int k:{1,2})for(int j=0;j<46;++j)data<<",s"<<k<<"_"<<j;
  data<<'\n';
  maps<<std::setprecision(13)<<"seed,speed,y0,r0,y1,r1,width,ego,initial,branches,primary,sign,change_ms,force\n";
  for(int i=begin;i<=end;++i){
    task(i,bank.at(i));
    if(i%10==0){std::cerr<<i<<std::endl;data.flush();maps.flush();}
  }
  data.close();maps.close();stopEgo();
}
