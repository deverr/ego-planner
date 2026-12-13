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
std::ofstream data,maps,live;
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
void fly(int seed,const string& arm,const string& prof,const std::vector<int>& schedule,
         const Gate& gate,int index,const Pool& pool){
  Points points=pool.at(index);
  Vec truth=Vec::Zero();
  Cubic b{points};
  Quad quad;auto initial=quad.getState();
  initial.x=b.at(0);initial.v=b.at(0,1);
  initial.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/(4*quad.getPropellerThrustCoefficient())));
  quad.setState(initial);
  quad.setExternalMoment(Vec::Zero());
  bool pos=seed>=3701?(std::mt19937(753100+seed)()&1):(seed%2);
  quad.setExternalForce(prof=="wind"?Vec(0,pos?.22:-.22,0):Vec::Zero());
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
  double ts[2]={b.closest(gate[0]),b.closest(gate[1])};
  Vec err[2]={Vec::Zero(),Vec::Zero()};
  for(int ms=0;ms<=4000;++ms){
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
      double u=ts[side]*1000-(ms-1);
      if(u>0 && u<=1)err[side]=last+u*(state.x-last)-b.at(ts[side]);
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
      while(next<obs.size() && schedule[next]<=ms)filter.observe(obs[next++]);
      double age=filter.ready()?ms-1000*filter.stamp():-1;
      ages.push_back(age);
      if(ms==fork_ms){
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
#ifdef EXECUTE_POLICY
        const auto start=std::chrono::steady_clock::now();
        const Choice best=selectRoute(arm,f,gate,pool);
        const auto end=std::chrono::steady_clock::now();
        double us=std::chrono::duration<double,std::micro>(end-start).count();
        live<<seed<<','<<arm<<','<<prof<<','<<best.id<<','<<best.score<<','<<us<<'\n';
        const Points& nextPath=pool.at(best.id);
        for(int order=0;order<=2;++order)
          if((b.at(1.25,order)-Cubic{nextPath}.at(1.25,order)).norm()>1e-10)
            throw std::logic_error("discontinuous fork");
        index=best.id;
        points=nextPath; // b holds a reference to points
        for(int j=0;j<2;++j)ts[j]=b.closest(gate[j]);
#endif
      }
      if(filter.ready()){
        const auto pred=filter.predict(ms*.001);
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        const double t=(ms-ms%10)*.001;
        ctrl.calculateControl(b.at(t),b.at(t,1),b.at(t,2),0,0,Vec(5.7,5.7,6.2),Vec(3.4,3.4,4.));
        const auto q=ctrl.getComputedOrientation();
        cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int j=0;j<3;++j)cmd.force[j]=ctrl.getComputedForce()[j];
      }
      err2+=(state.x-b.at(ms*.001)).squaredNorm();
    }
    const auto u=getControl(quad,cmd);
    for(double rpm:u.rpm)if(!std::isfinite(rpm))throw std::runtime_error("invalid control");
    quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
    quad.step(.001);
  }
  for(int side=0;side<2;++side){
    const Column& col=gate[side];
    double t=b.closest(col);
    const Vec n=(col.center-b.at(t)).normalized();
    double g=(col.center-b.at(t)).norm()-body-col.radius;
    std::array<Vec,5> hist;
    for(int j=0;j<5;++j)hist[j]=b.at(t-.25*j,2);
    // geometry-only companion and legacy prediction evaluated at historical age
    const double v=b.at(t,1).norm();
    double old=Query{arm,"envelope",std::min(1.,f.mean/100.),0}.eval(v,n,hist);
    data<<seed<<','<<arm<<','<<prof<<','<<index<<','<<side<<','<<g<<','<<t<<','<<n.x()<<','<<n.y()<<','<<v
        <<','<<f.age<<','<<f.mean<<','<<f.recent<<','<<f.frac<<','<<f.dp.x()<<','<<f.dp.y()
        <<','<<f.dv.x()<<','<<f.dv.y()<<','<<f.meanp.x()<<','<<f.meanp.y()<<','<<f.meanv.x()<<','<<f.meanv.y();
    for(auto& a:hist)data<<','<<a.x()<<','<<a.y();
    data<<','<<old<<','<<actual[side]<<','<<closest[side]<<','<<prefix<<','<<minz<<','<<std::sqrt(err2/800)
        <<','<<truth.x()<<','<<truth.y()
        <<','<<crosses<<','<<inside<<','<<err[side].head<2>().norm()<<','<<n.dot(err[side])<<','<<cross_ms<<','<<plane(points)*1000<<','<<Cubic{points}.at(plane(points),1).x()<<'\n';
  }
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
  for(const auto& d:profiles)for(auto arm:{"raw","kf10"})
#ifdef EXECUTE_POLICY
    if(!pool.empty())fly(seed,arm,d.first,d.second,gate,pool.begin()->first,pool);
#else
    for(const auto& p:pool)fly(seed,arm,d.first,d.second,gate,p.first,pool);
#endif
  maps<<seed<<','<<speed<<','<<y<<','<<r<<','<<gate[1].center.y()<<','<<s<<','<<spare<<','<<ok<<','<<base.accepted<<','<<count;
  if(seed>=3701)maps<<','<<primary<<','<<((std::mt19937(753100+seed)()&1)?1:-1);
  maps<<'\n';
}
int main(int argc,char** argv){
  if(argc!=5)return 2;
  auto bank=read(argv[4]);string dir=argv[3];
  int begin=std::stoi(argv[1]),end=std::stoi(argv[2]);
  data.open(dir+"/samples.csv");maps.open(dir+"/maps.csv");
  if(!data||!maps)return 3;
#ifdef EXECUTE_POLICY
  live.open(dir+"/live.csv");
  if(!live)return 4;
  live<<std::setprecision(13)<<"seed,arm,profile,action,score,us\n";
#endif
  startEgo(argc,argv);
  data<<std::setprecision(13)<<"seed,arm,profile,action,side,gap,time,nx,ny,speed,age,mean,recent,frac,ex,ey,evx,evy,mx,my,mvx,mvy,ax0,ay0,ax1,ay1,ax2,ay2,ax3,ay3,ax4,ay4,legacy,actual,min_ms,prefix_gap,zmin,rmse,fork_x,fork_y,crosses,inside,err_norm,err_proj,cross_ms,planned_ms,plane_v\n";
  maps<<std::setprecision(13)<<"seed,speed,y0,r0,y1,r1,width,ego,initial,branches"<<(begin>=3701?",primary,sign":"")<<"\n";
  for(int i=begin;i<=end;++i){
    task(i,bank.at(i));
    if(i%20==0){std::cerr<<i<<std::endl;data.flush();maps.flush();}
  }
  data.close();maps.close();stopEgo();
}
