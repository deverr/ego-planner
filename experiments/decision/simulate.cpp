// Five causal snapshots up to the fork. LIVE selects at 1450 ms.
#include "routes.h"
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
double segment(const Vec& p,const Vec& q,const Vec& c){
  Eigen::Vector2d v=(q-p).head<2>(),r=(p-c).head<2>();
  double u=std::max(0.,std::min(1.,-r.dot(v)/std::max(v.squaredNorm(),1.e-24)));
  return (r+u*v).norm();
}
struct Seen {
  Vec dp=Vec::Zero(),dv=Vec::Zero(),meanp=Vec::Zero(),meanv=Vec::Zero();
  double age=0,mean=0,recent=0,frac=0;
};
#include "policy.h"
int switchAt(int seed){
  std::mt19937 rng(991200+seed);
  return std::uniform_int_distribution<int>(1260,1580)(rng);
}
double magnitude(int seed){
  std::mt19937 rng(711313+seed);
  return seed>=5381?std::uniform_real_distribution<double>(.13,.31)(rng):.22;
}
struct Snapshot {
  Seen f;
  double shortForce,longForce,control,prev,older,oldest;
};
#ifdef LIVE
#include "online.h"
#endif
int fly(int seed,const string& arm,const string& prof,const std::vector<int>& schedule,
         const Gate& gate,int index,const Pool& pool,const string& event){
  Points points=pool.at(index);
  Vec truth=Vec::Zero();
  Cubic b{points};
  Quad quad;auto initial=quad.getState();
  initial.x=b.at(0);initial.v=b.at(0,1);
  initial.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/(4*quad.getPropellerThrustCoefficient())));
  quad.setState(initial);
  quad.setExternalMoment(Vec::Zero());
  bool pos=seed>=3701?(std::mt19937(753100+seed)()&1):(seed%2);
  const int change=switchAt(seed);
  if(seed>=5381&&seed<=5480)quad.setMotorTimeConstant(1./20);
  const double w=(pos?1.:-1.)*magnitude(seed);
  const double before=(event=="quiet"||event=="onset"||event=="other")?0:w;
  const double after=(event=="quiet"||event=="stop")?0:((event=="flip"||event=="other")?-w:w);
  quad.setExternalForce(Vec(0,before,0));
  LateralObserver estimator;
  std::vector<double> history;
  double correction=0;
  std::vector<Snapshot> snapshots;
  SO3Control ctrl;ctrl.setMass(.98);
  Command cmd{};cmd.qw=1;cmd.force[2]=.98*9.81;
  cmd.kR[0]=cmd.kR[1]=cmd.kR[2]=1.;
  cmd.kOm[0]=cmd.kOm[1]=.07;cmd.kOm[2]=.1;
  Predictor filter(mode(arm));
  std::mt19937 noise(95000+seed);
  std::normal_distribution<double> sample;
  std::vector<State> obs;
  std::vector<double> ages;
  size_t next=0;
  Seen f;
  Vec last=initial.x;
  double actual[2]={1.e9,1.e9},closest[2]={},prefix=1.e9,minz=1.e9;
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

      double g=segment(last,state.x,c.center)-body-c.radius;
      if(ms<=fork_ms)prefix=std::min(prefix,g);
      if(g<actual[side]){actual[side]=g;closest[side]=ms;}
    }
    last=state.x;
    if(ms==4000)break;
    if(ms%5==0){
      State s{ms*.001,state.x,state.v};
      for(int j=0;j<3;++j){s.p[j]+=.002*sample(noise);s.v[j]+=.02*sample(noise);}
      obs.push_back(s);
      while(next<obs.size() && schedule[next]<=ms){
        const auto& o=obs[next];
        filter.observe(o);
        estimator.observe(int(next),o.v.y(),o.v.norm());
        ++next;
      }
      correction=estimator.update(ms/5,true,2);
      history.push_back(correction);
      double age=filter.ready()?ms-1000*filter.stamp():-1;
      ages.push_back(age);
      if(ms==1250||ms==1350||ms==1400||ms==1450||ms==1500){
        f=Seen{};
        if(!filter.ready()||next<12)throw std::runtime_error("cold");
        truth=state.x;
        f.age=age;
        int count=0,shortN=0;
        for(int j=0;j<int(ages.size());++j)if(ages[j]>=0){
          f.mean+=ages[j];++count;
          if(j>=int(ages.size())-40){
            ++shortN;f.recent+=ages[j];f.frac+=ages[j]>120.0001;
          }
        }
        f.mean/=count;f.recent/=shortN;f.frac/=shortN;
        for(int i=0;i<12;++i){
          const auto& x=obs[next-1-i];
          Vec e=x.p-b.at(x.t),v=x.v-b.at(x.t,1);
          if(!i){f.dp=e;f.dv=v;}
          f.meanp+=e/12;f.meanv+=v/12;
        }
        snapshots.push_back({f,estimator.update(ms/5,true,1),estimator.update(ms/5,true,0),
                           correction,history[ms/5-10],history[ms/5-20],history[ms/5-40]});
#ifdef LIVE
        if(ms==1450){
          auto start=std::chrono::steady_clock::now();
          const Choice decision=decide(snapshots.back(),gate,pool);
          double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
          index=decision.id;
          points=pool.at(index); // all candidates identical until 1500 ms
          timing<<seed<<','<<prof<<','<<event<<','<<index<<','<<decision.score<<','<<us<<'\n';
        }
#endif
      }
      if(filter.ready()){
        const auto pred=filter.predict(ms*.001);
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        const double t=(ms-ms%10)*.001;
        Vec target=b.at(t);
        target.y()-=correction/5.7;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(5.7,5.7,6.2),Vec(3.4,3.4,4.));
        const auto q=ctrl.getComputedOrientation();
        cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
      err2+=(state.x-b.at(ms*.001)).squaredNorm();
    }
    const auto u=getControl(quad,cmd);
    for(double rpm:u.rpm)if(!std::isfinite(rpm))throw std::runtime_error("invalid control");
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    estimator.command(cmd.force[1],ms+1);
    quad.step(.001);
  }
  data<<seed<<','<<prof<<','<<event<<','<<index<<','<<actual[0]<<','<<actual[1]<<','<<cross_ms
      <<','<<crosses<<','<<inside<<','<<prefix<<','<<minz<<','<<truth.x()<<','<<truth.y();
  for(const auto& h:snapshots){
    const auto& x=h.f;
    data<<','<<x.age<<','<<x.mean<<','<<x.recent<<','<<x.frac
        <<','<<x.dp.x()<<','<<x.dp.y()<<','<<x.dv.x()<<','<<x.dv.y()
        <<','<<x.meanp.x()<<','<<x.meanp.y()<<','<<x.meanv.x()<<','<<x.meanv.y()
        <<','<<h.shortForce<<','<<h.longForce<<','<<h.control<<','<<h.prev<<','<<h.older<<','<<h.oldest;
  }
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
#ifdef DENSE
  auto extended=lateRoutes(source,gate,true);
  for(auto& z:pool)if((extended.at(z.first)-z.second).norm()>1e-12)
    throw std::logic_error("non-nested actions");
  pool=std::move(extended);
#endif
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
#ifdef LIVE
    if(p.first!=pool.begin()->first)continue;
#endif
    std::vector<string> events={"steady","flip","quiet","onset"};
    if(seed>=5601){events.push_back("stop");events.push_back("other");}
    for(const auto& d:profiles)for(const auto& event:events)
       fly(seed,"kf10",d.first,d.second,gate,p.first,pool,event);
  }
  maps<<seed<<','<<speed<<','<<y<<','<<r<<','<<gate[1].center.y()<<','<<s<<','<<spare<<','<<ok<<','<<base.accepted<<','<<count;
  if(seed>=3701)maps<<','<<primary<<','<<((std::mt19937(753100+seed)()&1)?1:-1);
  maps<<','<<switchAt(seed)<<','<<magnitude(seed)<<'\n';
}
int main(int argc,char** argv){
  if(argc!=5)return 2;
  auto bank=read(argv[4]);string dir=argv[3];
  int begin=std::stoi(argv[1]),end=std::stoi(argv[2]);
  data.open(dir+"/samples.csv");maps.open(dir+"/maps.csv");
  if(!data||!maps)return 3;
  trace.open(dir+"/routes.csv");
  if(!trace)return 4;
  trace<<std::setprecision(13)<<"seed,action,side,gap,time,nx,ny,speed,ax0,ay0,ax1,ay1,ax2,ay2,ax3,ay3,ax4,ay4\n";
#ifdef LIVE
  timing.open(dir+"/decisions.csv");
  if(!timing)return 5;
  timing<<std::setprecision(13)<<"seed,profile,event,action,score,us\n";
#endif
  startEgo(argc,argv);
  data<<std::setprecision(13)<<"seed,profile,event,action,actual0,actual1,cross_ms,crosses,inside,prefix_gap,zmin,fork_x,fork_y";
  for(int ms:{1250,1350,1400,1450,1500})
    for(auto name:{"age","mean","recent","frac","ex","ey","evx","evy","mx","my","mvx","mvy","fast","slow","ctrl","lag50","lag100","lag200"})
      data<<','<<name<<ms;
  data<<'\n';
  maps<<std::setprecision(13)<<"seed,speed,y0,r0,y1,r1,width,ego,initial,branches,primary,sign,change_ms,force\n";
  for(int i=begin;i<=end;++i){
    task(i,bank.at(i));
    if(i%10==0){std::cerr<<i<<std::endl;data.flush();maps.flush();}
  }
  data.close();maps.close();stopEgo();
}
