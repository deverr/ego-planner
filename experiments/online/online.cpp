#include "selector.h"
#include "../age/bench.h"
#include <bspline_opt/uniform_bspline.h>
#include <quadrotor_simulator/Quadrotor.h>
#include <so3_control/SO3Control.h>
#include <uav_utils/geometry_utils.h>
#include "mixer.inc"
#include <fstream>
#include <chrono>
using namespace clearance;
using Spline=ego_planner::UniformBspline;
using Quad=QuadrotorSimulator::Quadrotor;
using Clock=std::chrono::steady_clock;
std::ofstream logs,episodes,traces,checks;
struct Map {
  double speed;
  std::array<Gate,stages> gates;
  explicit Map(int seed,bool narrow) {
    std::mt19937 gen(79999+seed);
    std::uniform_real_distribution<double> u(0,1);
    speed=2.25+.95*u(gen);
    for(auto& g:gates){
      double side=u(gen)<.5?1:-1;
      double r=.22+.19*u(gen),s=.24+.15*u(gen);
      double y=side*(.10+.33*u(gen));
      double spare=narrow?.06+.16*u(gen):.10+.50*u(gen);
      g[0]={Vec(0,y,2),r};
      g[1]={Vec(0,y-side*(2*body+r+s+spare),2),s};
    }
  }
  Vec origin(int k)const{return Vec(speed*(2+4*k),0,0);}
};
double seg(const Vec& p,const Vec& q,const Vec& c){
  Eigen::Vector2d v=(q-p).head<2>(),r=(p-c).head<2>();
  double u=std::max(0.,std::min(1.,-r.dot(v)/std::max(v.squaredNorm(),1e-24)));
  return (r+u*v).norm();
}
void fly(int seed,int first,const Map& map,const Schedule& sched,const Query& model){
  Quad quad;
  auto init=quad.getState();
  init.x=Vec(0,0,2);init.v=Vec(map.speed,0,0);
  init.motor_rpm.setConstant(std::sqrt(quad.getMass()*quad.getGravity()/(4*quad.getPropellerThrustCoefficient())));
  quad.setState(init);quad.setExternalMoment(Vec::Zero());quad.setExternalForce(Vec::Zero());
  SO3Control ctrl;ctrl.setMass(.98);
  Command cmd{};cmd.qw=1;cmd.force[2]=.98*9.81;
  cmd.kR[0]=cmd.kR[1]=cmd.kR[2]=1.;
  cmd.kOm[0]=cmd.kOm[1]=.07;cmd.kOm[2]=.1;
  Channel link(22000+seed,sched);Predictor filter(mode(model.arm));
  std::mt19937 noise(95000+seed);std::normal_distribution<double> sample;
  double minGap=1e6,minRef=1e6,dist=0,arc=0,exposed=0,err2=0,maxJoin=0;
  Vec prev=init.x,prevref=init.x;
  std::string status="complete";
  Points last;
  int count=0,done=0;
  double useAge=0,ageN=0;
  const string key=std::to_string(seed)+","+model.arm+","+sched.name+","+model.rule;
  for(int k=0;k<stages;++k){
    auto t0=Clock::now();
    Points seedQ(3,knots+3),ego;
    const Vec origin=map.origin(k);
    const Gate& gate=map.gates[k];
    for(int i=0;i<seedQ.cols();++i)seedQ.col(i)=Vec(map.speed*((i-1)*knot-2.),0.,2.);
    if(k) {
      for(int i=0;i<3;++i)seedQ.col(i)=last.col(16+i)-Vec(4*map.speed,0,0);
      // Decay the previous lateral displacement instead of resetting it abruptly.
      for(int i=3;i<9;++i)seedQ.col(i).y()=seedQ.col(2).y()*(9-i)/7.;
    }
    bool ok=rebound(seedQ,gate,ego,k*step_ms);
    auto t1=Clock::now();
    Pick pick;
    if(ok)pick=choose(seedQ,ego,gate,model);
    auto t2=Clock::now();
    if(!ok)status="ego_failed";
    else if(!pick.accepted)status="no_candidate";
    logs<<key<<','<<k<<','<<status<<','<<map.speed<<','<<gate[0].center.y()<<','<<gate[0].radius<<','
        <<gate[1].center.y()<<','<<gate[1].radius<<','<<pick.accepted<<','<<pick.scale<<','
        <<pick.min_gap<<','<<pick.max_req<<','<<pick.slack<<','
        <<std::chrono::duration<double,std::milli>(t1-t0).count()<<','
        <<std::chrono::duration<double,std::milli>(t2-t1).count()<<'\n';
    if(status!="complete")break;
    Cubic b{pick.q};
    if(k) {
      for(int j=0;j<3;++j) {
        Vec difference=b.at(0,j)-Cubic{last}.at(4.,j);
        if(j==0)difference.x()+=map.speed*4;
        maxJoin=std::max(maxJoin,difference.norm());
      }
      if(maxJoin>1.e-7)throw std::runtime_error("C2 join failed");
    }
    last=pick.q;
    Spline sp(last,3,knot),sv=sp.getDerivative(),sa=sv.getDerivative();
    int duration=k==stages-1?5000:step_ms;
    for(int j=0;j<duration;++j){
      int ms=k*step_ms+j;
      auto state=quad.getState();
      Vec ref=b.at(j*.001)+origin;
      if(ms%5==0){
        State y{ms*.001,state.x,state.v};
        for(int h=0;h<3;++h){y.p[h]+=.002*sample(noise);y.v[h]+=.02*sample(noise);}
        link.push(ms,y);
      }
      link.deliver(ms,filter);
      if(ms%5==0&&filter.ready()){
        auto pred=filter.predict(ms*.001);
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        double t=(j-j%10)*.001;
        Vec p=sp.evaluateDeBoorT(t),v=sv.evaluateDeBoorT(t),a=sa.evaluateDeBoorT(t);
        if((p-b.at(t)).norm()+(v-b.at(t,1)).norm()+(a-b.at(t,2)).norm()>1.e-7)
          throw std::runtime_error("spline mismatch");
        ctrl.calculateControl(p+origin,v,a,0,0,Vec(5.7,5.7,6.2),Vec(3.4,3.4,4.));
        auto q=ctrl.getComputedOrientation();cmd.qw=q.w();cmd.qx=q.x();cmd.qy=q.y();cmd.qz=q.z();
        for(int h=0;h<3;++h)cmd.force[h]=ctrl.getComputedForce()[h];
        if(ms>=500){useAge+=ms-1000*filter.stamp();ageN++;}
      }
      // Only the evaluator has access to all future columns.
      double nowGap=1e6;
      for(int z=0;z<stages;++z)for(auto& col:map.gates[z]){
        const Vec c=col.center+map.origin(z);
        nowGap=std::min(nowGap,seg(prev,state.x,c)-body-col.radius);
        minRef=std::min(minRef,seg(prevref,ref,c)-body-col.radius);
      }
      minGap=std::min(minGap,nowGap);exposed+=.001*(nowGap<=0);
      dist+=(state.x-prev).norm();arc+=(ref-prevref).norm();
      if(seed==first&&ms%20==0)traces<<key<<','<<ms<<','<<ref.x()<<','<<ref.y()<<','<<state.x.x()<<','<<state.x.y()<<','<<nowGap<<'\n';
      prev=state.x;prevref=ref;err2+=(ref-state.x).squaredNorm();++count;
      const auto u=getControl(quad,cmd);
      for(auto rpm:u.rpm)if(!std::isfinite(rpm))throw std::runtime_error("nonfinite command");
      quad.setInput(u.rpm[0],u.rpm[1],u.rpm[2],u.rpm[3]);quad.step(.001);
    }
    ++done;
  }
  double end=(prev-Vec(13*map.speed,0,2)).norm();
  if(done==stages&&end>.5)status="miss";
  episodes<<key<<','<<status<<','<<done<<','<<map.speed<<','<<dist<<','<<arc<<','
    <<(count?minRef:NAN)<<','<<(count?minGap:NAN)<<','<<exposed<<','<<(count?std::sqrt(err2/count):NAN)
    <<','<<end<<','<<(ageN?useAge/ageN:NAN)<<','<<maxJoin<<'\n';
}
int main(int argc,char** argv){
  if(argc<4)return 2;
  int first=std::stoi(argv[1]), last=std::stoi(argv[2]);
  const string dir=argv[3];
  bool narrow=argc>4&&string(argv[4])=="narrow";
  std::vector<string> rules={"ego","zero","cm_1","cm_2","cm_3","cm_5","cm_8","constant","speed_age","envelope_geo","envelope"};
  if(narrow)rules={"ego","zero","cm_2","envelope_geo","envelope","mismatch"};
  startEgo(argc,argv);
  episodes.open(dir+"/episodes.csv");logs.open(dir+"/gates.csv");traces.open(dir+"/trace.csv");checks.open(dir+"/parity.csv");
  for(auto f:{&episodes,&logs,&traces,&checks}){if(!*f)return 3;*f<<std::setprecision(13);}
  episodes<<"seed,arm,profile,rule,status,stages,speed,length,ref_length,ref_gap,gap,inside_s,rmse,end_error,age_ms,join_error\n";
  logs<<"seed,arm,profile,rule,stage,status,speed,y0,r0,y1,r1,n_ok,scale,planned_gap,max_req,slack,ego_ms,scan_ms\n";
  traces<<"seed,arm,profile,rule,ms,rx,ry,x,y,gap\n";
  checks<<"arm,profile,rule,id,margin\n";
  std::vector<Schedule> schedules={{"zero",0,0},{"fixed100",100,0},{"fifo50",50,25}};
  for(int s=first;s<=last;++s){
    const Map map(s,narrow);
    for(auto arm:{"raw","kf10"})for(auto& sched:schedules)
      for(const auto& rule:rules){
        Query query{arm,rule,.01*sched.base,double(sched.jitter>0)};
        if(rule=="mismatch"){
          query.h=sched.name=="zero"?1.:sched.name=="fixed100"?.5:0.;
          query.fifo=double(sched.name=="fixed100");
        }
        if(s==first)for(int i=0;i<4;++i){
          std::array<Vec,5> hist;
          for(int j=0;j<5;++j)hist[j]=Vec(.3*j,(j-2)*.4+i*.5-.75,0);
          checks<<arm<<','<<sched.name<<','<<rule<<','<<i<<','<<query.eval(2.5,Vec(0,1,0),hist)<<'\n';
        }
        fly(s,first,map,sched,query);
      }
    logs.flush();episodes.flush();std::cerr<<"completed "<<s<<std::endl;
  }
  episodes.close();logs.close();traces.close();checks.close();
  stopEgo();
}
