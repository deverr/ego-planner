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
using namespace clearance;
using Quad=QuadrotorSimulator::Quadrotor;
#include "reference.h"
#include "smooth.h"
#include "observer.h"
#include "../links/horizon.h"
double fraction(const Vec& p,const Vec& q,const Vec& c){
  Eigen::Vector2d v=(q-p).head<2>(),r=(p-c).head<2>();
  double u=std::max(0.,std::min(1.,-r.dot(v)/std::max(v.squaredNorm(),1.e-24)));
  return u;
}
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
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point start){
  return 1e3*std::chrono::duration<double>(Clock::now()-start).count();
}
struct ArrivalTrace {string profile;int extra;std::vector<int> release;};
std::map<int,ArrivalTrace> read(const string& path){
  std::ifstream file(path);
  std::map<int,ArrivalTrace> bank;
  string line;
  while(std::getline(file,line)){
    std::replace(line.begin(),line.end(),',',' ');
    int key,value;std::istringstream in(line);in>>key;
    auto& z=bank[key];in>>z.profile>>z.extra;
    while(in>>value)z.release.push_back(value);
    if(z.release.size()!=4400)throw std::logic_error("timing trace");
  }
  return bank;
}
std::ofstream episodes,gates,decisions,trace;
struct Course {
  Gate obstacle[3];
  double speed,phase,force;
  std::vector<double> wind;
  Vec origin(int i)const{return Vec((4*i+2)*speed,0,0);}
  explicit Course(int seed){
    std::mt19937 gen(987511+seed);
    std::uniform_real_distribution<double> rand(0.,1.);
    speed=2.25+.95*rand(gen);
    double side=rand(gen)<.5?1.:-1.;
    for(auto& gate:obstacle){
      const double y=side*(.26+.27*rand(gen)),r=.22+.19*rand(gen),s=.24+.15*rand(gen);
      double width=.025+.080*rand(gen);
      gate={{{Vec(0,y,2),r},{Vec(0,y-side*(r+s+2*body+width),2),s}}};
      side=-side;
    }
    phase=rand(gen)*6.28318530718;
    force=.13+.18*rand(gen);
    double val=0;int change=0;
    for(int ms=0;ms<22000;++ms){
      if(ms==change){val=(rand(gen)<.5?1.:-1.)*force;change+=700+int(700*rand(gen));}
      wind.push_back(.8*val+.2*force*std::sin(ms*.007+phase));
    }
  }
};
struct Local {
  Points path,anchor;
  Pool pool;
  Reference poly;
  Decision choice;
  bool polynomial=false,fallback=false;
  int duration=4000;
  double solve_ms=0,join=0;
  PVA at(int j)const{
    if(polynomial)return poly.samples.at(j);
    Cubic s{path};
    return {s.at(j*.001),s.at(j*.001,1),s.at(j*.001,2)};
  }
  bool make(const Gate& gate,double speed,int start,const string& rule,const Points& prev){
    polynomial=(rule=="gcopter"||rule=="gc_center"||rule=="minco");
    if(polynomial){
      if(!gcPlan(speed,gate,rule=="minco"?1:(rule=="gc_center"?2:0),poly))return false;
      duration=int(poly.samples.size())-1;
      return true;
    }
    Points seed(3,knots+3),ego;
    for(int i=0;i<seed.cols();++i)seed.col(i)=Vec(speed*((i-1)*knot-2.),0.,2.);
    if(prev.size()){
      for(int i=0;i<3;++i)seed.col(i)=prev.col(16+i)-Vec(4*speed,0,0);
      for(int i=3;i<9;++i)seed.col(i).y()=seed.col(2).y()*(9-i)/7.;
    }
    if(rule=="smooth"||rule=="smooth_twice"){
      anchor=path=centeredSpline(seed,gate);
      choice.id=1;
      return true;
    }
    bool ok=rebound(seed,gate,ego,start);
    if(rule=="ego"){
      if(!ok)return false;
      path=ego;return true;
    }
    Pick base;
    if(ok)base=choose(seed,ego,gate,Query{"raw","zero",0.,0.});
    auto prepare=[&](Points q){
      // Return to the common reference state at 4 s, before solving the next gate.
      for(int i=16;i<q.cols();++i)q.col(i)=seed.col(i);
      Pool temp=lateRoutes(q,gate);
      for(auto& it:temp)if(it.first>=4){
        constexpr double lag[]={.06,.18,.36,.42,.36,.18,.06};
        for(int i=9;i<q.cols();++i)it.second(0,i)=q(0,i)-(i<16?lag[i-9]:0);
      }
      for(auto& it:temp)if(valid(it.second,gate))pool.emplace(it);
    };
    if(base.accepted)prepare(base.q);
    if(!pool.count(1)&&!pool.count(0)){
      pool.clear();fallback=true;
      Points guide=seed;
      const double y=gate[0].center.y()-direction(gate)*(body+gate[0].radius+width(gate)*.5);
      for(int i=3;i<16;++i){
        double u=std::min(1.,std::min(i-2,16-i)/6.);
        guide(1,i)=y*u*u*u*(10+u*(-15+6*u));
      }
      prepare(guide);
    }
    if(pool.empty())return false;
    choice.id=middle(pool);anchor=path=pool.at(choice.id);return true;
  }
};
void fly(int seed,const Course& map,const ArrivalTrace& schedule,const string& rule){
  Quad quad;auto init=quad.getState();
  init.x=Vec(0,0,2);init.v=Vec(map.speed,0,0);
  init.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/(4*quad.getPropellerThrustCoefficient())));
  quad.setState(init);quad.setExternalMoment(Vec::Zero());
  if((seed>8340 && seed<=8460)||(seed>9160&&seed<=9240)||seed>10324)quad.setMotorTimeConstant(.050);
  SO3Control ctrl;ctrl.setMass(.98);
  Command cmd{};cmd.qw=1;cmd.force[2]=.98*9.81;
  cmd.kR[0]=cmd.kR[1]=cmd.kR[2]=1.;
  cmd.kOm[0]=cmd.kOm[1]=.07;cmd.kOm[2]=.1;
  Predictor filter(mode("kf10"));LateralObserver estimator;
  std::vector<double> ages,corrections;std::vector<State> obs;
  std::mt19937 noise(675000+seed);std::normal_distribution<double> sample;
  int next=0,ms=0,done=0,refViol=0;
  int crosses[3]={},inside[3]={};
  double when[3]={-1,-1,-1},actual[3]={1e5,1e5,1e5},refgap[3]={1e5,1e5,1e5};
  double minz=2,maxv=0,maxa=0,join=0;
  PVA last{init.x,init.v,Vec::Zero()};
  PVA commandRef=last;
  Points prev;
  string status="complete";
  const bool adjustable=(rule=="smooth_twice"||rule=="tree"||rule=="once"||rule=="twice"||rule=="fixed");
  for(int k=0;k<3;++k){
    const int start=ms;
    auto& g=map.obstacle[k];
    Vec org=map.origin(k);
    Local segment;
    auto begin=Clock::now();
    bool ok=segment.make(g,map.speed,start,rule,prev);
    segment.solve_ms=elapsed(begin);
    if(!ok){
      status="no_plan";
      decisions<<seed<<','<<rule<<','<<k<<','<<start<<",0,0,0,"<<segment.solve_ms<<",0,0,0,0,0,0,0,0,0\n";
      break;
    }
    auto first=segment.at(0);
    segment.join=std::max({(first.p+org-last.p).norm(),(first.v-last.v).norm(),(first.a-last.a).norm()});
    join=std::max(join,segment.join);
    double age1=0,age2=0;
    for(int j=0;j<segment.duration;++j,++ms){
      auto state=quad.getState();
      quad.setExternalForce(Vec(0,map.wind.at(ms),0));
      if(ms%5==0){
        State s{ms*.001,state.x,state.v};
        for(int l=0;l<3;++l){s.p[l]+=.002*sample(noise);s.v[l]+=.02*sample(noise);}
        obs.push_back(s);
        while(next<int(obs.size()) && schedule.release.at(next)<=ms){
          auto& o=obs[next];filter.observe(o);estimator.observe(next,o.v.y(),o.v.norm());++next;
        }
        const double corr=estimator.update(ms/5,true,2);
        ages.push_back(next?ms-5.*(next-1):0.);
        corrections.push_back(corr);
        if(adjustable && (j==1450||j==1700)){
          auto clock=Clock::now();
          const int step=j==1700;
          Points old=segment.path;
          if(next<61)throw std::logic_error("cold");
          std::vector<State> recent(obs.begin()+next-61,obs.begin()+next);
          for(auto& v:recent){v.t-=start*.001;v.p-=org;}
          auto x=sense(ms,61,recent,ages,corrections,estimator,segment.path,segment.anchor,g,segment.choice.a);
          canonical(x);
          decide(rule=="smooth_twice"?"twice":rule,step,x,g,segment.pool,segment.path,segment.choice);
          check(old,segment.path,g,step);
          (step?segment.choice.us2:segment.choice.us1)=1000*elapsed(clock);
          (step?age2:age1)=ages.back();
        }
        if(ms%10==0){commandRef=segment.at(j);commandRef.p+=org;}
        if(filter.ready()){
          State pred=forecast(filter,ms*.001,"quadratic");
          ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
          const auto& ref=commandRef;
          Vec target=ref.p;target.y()-=corr/5.7;
          ctrl.calculateControl(target,ref.v,ref.a,0,0,Vec(5.7,5.7,6.2),Vec(3.4,3.4,4.));
          auto q=ctrl.getComputedOrientation();
          cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
          for(int l=0;l<3;++l)cmd.force[l]=ctrl.getComputedForce()[l];
        }
      }
      auto u=getControl(quad,cmd);
      quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);
      estimator.command(cmd.force[1],ms+1);
      quad.step(.001);
      Vec p=state.x,v=quad.getState().x;
      if(!v.allFinite())throw std::runtime_error("state");
      minz=std::min(minz,v.z());
      PVA r=segment.at(j+1);r.p+=org;
      maxv=std::max(maxv,r.v.norm());maxa=std::max(maxa,r.a.norm());
      if(r.v.norm()>4.30001||r.a.norm()>2.80001||r.v.x()<.99999)++refViol;
      for(int l=0;l<3;++l){
        const Vec center=map.origin(l);
        if((p.x()<center.x())!=(v.x()<center.x())){
          ++crosses[l];
          double f=(center.x()-p.x())/(v.x()-p.x());
          double y=p.y()+f*(v.y()-p.y());
          inside[l]+=p.x()<v.x()&&(y-map.obstacle[l][0].center.y())*(y-map.obstacle[l][1].center.y())<0;
          when[l]=ms+f;
        }
        for(auto& col:map.obstacle[l]){
          const Vec c=center+col.center;
          const Vec a=p+fraction(p,v,c)*(v-p)-c;
          const Vec b=last.p+fraction(last.p,r.p,c)*(r.p-last.p)-c;
          actual[l]=std::min(actual[l],a.head<2>().norm()-body-col.radius);
          refgap[l]=std::min(refgap[l],b.head<2>().norm()-body-col.radius);
        }
      }
      if(seed%30==1 && ms%10==0)trace<<seed<<','<<rule<<','<<ms<<','<<p.x()<<','<<p.y()<<','<<last.p.x()<<','<<last.p.y()<<'\n';
      last=r;
    }
    ++done;prev=segment.path;
    auto& z=segment.choice;
    decisions<<seed<<','<<rule<<','<<k<<','<<start<<','<<segment.duration<<",1,"<<segment.fallback<<','<<segment.solve_ms<<','<<segment.join<<','<<z.id<<','<<z.a<<','<<z.b<<','<<z.us1<<','<<z.us2<<','<<age1<<','<<age2<<','<<next<<'\n';
  }
  double error=(quad.getState().x-Vec(12*map.speed,0,2)).norm();
  episodes<<seed<<','<<schedule.profile<<','<<schedule.extra<<','<<rule<<','<<status<<','<<done<<','<<ms<<','<<error<<','<<minz<<','<<maxv<<','<<maxa<<','<<refViol<<','<<join;
  for(int k=0;k<3;++k)episodes<<','<<actual[k]<<','<<refgap[k]<<','<<when[k]<<','<<crosses[k]<<','<<inside[k];
  episodes<<'\n';
}
int main(int argc,char** argv){
  const bool matched=argc==6;
  if(argc!=5&&!matched)return 2;
  const int extra=matched?std::stoi(argv[5]):0;
  if(matched&&extra!=0&&extra!=50&&extra!=100)return 2;
  int a=std::stoi(argv[1]),b=std::stoi(argv[2]);
  const string out=argv[3];auto schedules=read(argv[4]);
  startEgo(argc,argv);
  episodes.open(out+"/episodes.csv");gates.open(out+"/gates.csv");
  decisions.open(out+"/decisions.csv");trace.open(out+"/trace.csv");
  if(!episodes||!gates||!decisions||!trace)return 3;
  for(auto f:{&episodes,&gates,&decisions,&trace})*f<<std::setprecision(13);
  episodes<<"seed,profile,extra,rule,status,done,ms,error,minz,maxv,maxa,violation,join";
  for(int k=0;k<3;k++)for(auto name:{"gap","ref","when","crosses","inside"})episodes<<','<<name<<k;
  episodes<<'\n';
  gates<<"seed,stage,speed,force,phase,y0,r0,y1,r1,width\n";
  decisions<<"seed,rule,stage,start,duration,ok,fallback,solve_ms,join,id,a,b,us1,us2,age1,age2,delivered\n";
  trace<<"seed,rule,ms,x,y,rx,ry\n";
  for(int seed=a;seed<=b;seed++){
    Course map(seed);
    for(int j=0;j<3;++j){
      auto& g=map.obstacle[j];
      gates<<seed<<','<<j<<','<<map.speed<<','<<map.force<<','<<map.phase<<','<<g[0].center.y()<<','<<g[0].radius<<','<<g[1].center.y()<<','<<g[1].radius<<','<<width(g)<<'\n';
    }
    if(matched){
      if(seed<9001||(seed>9240&&seed<10001)||seed>10486)throw std::invalid_argument("matched seed");
      auto z=schedules.at(seed);
      if(z.extra!=0)throw std::invalid_argument("base delay");
      z.extra=extra;
      for(size_t j=120;j<z.release.size();++j)z.release[j]+=extra;
      for(auto rule:{"minco","twice","smooth","smooth_twice"})fly(seed,map,z,rule);
    }else for(auto rule:{"ego","gcopter","gc_center","minco","fixed","tree","once","twice"})
      fly(seed,map,schedules.at(seed),rule);
    if(seed%10==0){std::cerr<<seed<<std::endl;episodes.flush();decisions.flush();}
  }
  stopEgo();
}
