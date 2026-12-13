// Causal observations are frozen once, at fork_ms. Only the response
// columns (actual gap, etc.) can depend on execution past this instant.
#include "candidates.h"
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
constexpr int fork_ms=1250;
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
#ifdef EXECUTE_POLICY
#include "policy.h"
#endif
int switchAt(int seed){
  std::mt19937 rng(991200+seed);
  return seed>=4401?std::uniform_int_distribution<int>(1300,1650)(rng):1350;
}
int fly(int seed,const string& arm,const string& prof,const std::vector<int>& schedule,
         const Gate& gate,int index,const Pool& pool,const string& event,const string& method,int fixed){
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
  if(seed>=4261&&seed<4401)quad.setMotorTimeConstant(1./20);
  const double w=pos?.22:-.22;
  const double before=(event=="quiet"||event=="onset")?0:w;
  const double after=(event=="quiet"||event=="stop")?0:(event=="flip"?-w:w);
  quad.setExternalForce(Vec(0,before,0));
  LateralObserver estimator;
  double correction=0,atFork=0,sumError=0,postError=0,desired=0;
  int nPre=0,nPost=0;
  const int modeId=method=="fast"?1:method=="fixed"?2:method=="lead"?3:0;
  const bool record=seed%40==1;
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
      if(modeId||method=="source"||method=="locked"||method=="current")
        correction=estimator.update(ms/5,method!="current",modeId);
      double age=filter.ready()?ms-1000*filter.stamp():-1;
      ages.push_back(age);
      if(ms==fork_ms){
        if(!filter.ready()||next<12)throw std::runtime_error("cold");
        truth=state.x;atFork=correction;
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
#ifdef EXECUTE_POLICY
        Choice best=selectRoute(arm,f,gate,pool);
        desired=best.id;
        if(method=="locked")best.id=fixed;
        const Points& nextPath=pool.at(best.id);
        for(int order=0;order<=2;++order)
          if((b.at(1.25,order)-Cubic{nextPath}.at(1.25,order)).norm()>1e-10)
            throw std::logic_error("discontinuous fork");
        index=best.id;
        points=nextPath; // b holds a reference to points

#endif
      }
      if(filter.ready()){
        const auto pred=filter.predict(ms*.001);
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        const double t=(ms-ms%10)*.001;
        if(method=="integral")
          correction=LateralObserver::cap(correction+4.*.005*(pred.p.y()-b.at(t).y()));
        Vec target=b.at(t);
        target.y()-=correction/5.7;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(5.7,5.7,6.2),Vec(3.4,3.4,4.));
        const auto q=ctrl.getComputedOrientation();
        cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
      if(ms>=700&&ms<1250){sumError+=std::abs(correction-before);++nPre;}
      if(ms>=1650&&ms<2150){postError+=std::abs(correction-after);++nPost;}
      if(record)trace<<seed<<','<<arm<<','<<prof<<','<<event<<','<<method<<','<<ms<<','
        <<next<<','<<age<<','<<cmd.force[1]<<','<<s.v.y()<<','<<s.v.norm()<<','<<correction<<','
        <<(ms<change?before:after)<<','<<state.x.y()-b.at(ms*.001).y()<<'\n';
      err2+=(state.x-b.at(ms*.001)).squaredNorm();
    }
    const auto u=getControl(quad,cmd);
    for(double rpm:u.rpm)if(!std::isfinite(rpm))throw std::runtime_error("invalid control");
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    estimator.command(cmd.force[1],ms+1);
    quad.step(.001);
  }
  double gap=1e9;
  for(const auto& c:gate)gap=std::min(gap,std::sqrt(b.distance2(b.closest(c),c))-body-c.radius);
  data<<seed<<','<<arm<<','<<prof<<','<<event<<','<<method<<','<<index<<','<<desired<<','
      <<f.age<<','<<f.mean<<','<<f.dp.y()<<','<<f.dv.y()<<','<<atFork<<','<<sumError/nPre<<','
      <<postError/nPost<<','<<cross_ms<<','<<crosses<<','<<inside<<','<<gap<<','<<actual[0]<<','
      <<actual[1]<<','<<prefix<<','<<minz<<','<<std::sqrt(err2/800)<<','<<truth.y()<<'\n';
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
  if(base.accepted)pool=candidates(base.q,gate);
  const int primary=pool.size();
  if(seed>=3701 && pool.empty()){
    // Before flight only. Leave the first/last three control points untouched.
    Points guide=q;
    double center=y-sign*(body+r+spare*.5);
    for(int i=3;i<16;++i){
      double z=std::min(1.,std::min(i-2,16-i)/6.);
      guide(1,i)=center*z*z*z*(10+z*(-15+6*z));
    }
    pool=candidates(guide,gate);
  }
  int count=pool.size();
  if(!pool.empty())for(const auto& d:profiles)for(auto arm:{"raw","kf10"})
    for(string event:{"quiet","steady","stop","flip","onset"}){
      if(seed>=4261&&seed<4401&&(event=="stop"||event=="onset"))continue;
      int fixed=-1;
      std::vector<string> methods={"base","integral","current","source","locked"};
      if(seed>=4401)methods={"base","source","fast","fixed","lead"};
      for(const string& method:methods){
        int picked=fly(seed,arm,d.first,d.second,gate,pool.begin()->first,pool,event,method,fixed);
        if(method=="base")fixed=picked;
      }
    }
  maps<<seed<<','<<speed<<','<<y<<','<<r<<','<<gate[1].center.y()<<','<<s<<','<<spare<<','<<ok<<','<<base.accepted<<','<<count;
  if(seed>=3701)maps<<','<<primary<<','<<((std::mt19937(753100+seed)()&1)?1:-1);
  maps<<','<<switchAt(seed)<<'\n';
}
int main(int argc,char** argv){
  if(argc!=5)return 2;
  auto bank=read(argv[4]);string dir=argv[3];
  int begin=std::stoi(argv[1]),end=std::stoi(argv[2]);
  data.open(dir+"/samples.csv");maps.open(dir+"/maps.csv");
  if(!data||!maps)return 3;
  trace.open(dir+"/trace.csv");
  if(!trace)return 4;
  trace<<std::setprecision(13)<<"seed,arm,profile,event,method,ms,received,age,command,vy,speed,applied,force,error_y\n";
  startEgo(argc,argv);
  data<<std::setprecision(13)<<"seed,arm,profile,event,method,action,preferred,age,mean_age,ey,evy,estimate,pre_mae,post_mae,cross_ms,crosses,inside,gap,actual0,actual1,prefix_gap,zmin,rmse,fork_y\n";
  maps<<std::setprecision(13)<<"seed,speed,y0,r0,y1,r1,width,ego,initial,branches"<<(begin>=3701?",primary,sign,change_ms":"")<<"\n";
  for(int i=begin;i<=end;++i){
    task(i,bank.at(i));
    if(i%10==0){std::cerr<<i<<std::endl;data.flush();maps.flush();}
  }
  data.close();maps.close();stopEgo();
}
