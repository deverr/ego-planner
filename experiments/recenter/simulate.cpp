// Matched EGO single-gate simulation. Online decisions receive delivered measurements only.
#include "planner.h"
using namespace recenter;
#include "../age/bench.h"
#include <quadrotor_simulator/Quadrotor.h>
#include <so3_control/SO3Control.h>
#include <uav_utils/geometry_utils.h>
#include "mixer.inc"
#include "gains.h"
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <map>
using namespace clearance;
using Quad=QuadrotorSimulator::Quadrotor;
constexpr int fork_ms=1500;
using Schedules=std::map<int,std::map<string,std::vector<int>>>;
#include "observer.h"
std::ofstream data,maps,trace;
#ifdef OOD
std::ofstream percLog;
#endif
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
// Out-of-distribution families (build with -DOOD, choose with env OOD=...).
// Without -DOOD the family is always empty and nothing below changes a flight.
std::string& familySlot(){
#ifdef OOD
  static std::string f=std::getenv("OOD")?std::getenv("OOD"):"";
#else
  static std::string f;
#endif
  return f;
}
const std::string& family(){return familySlot();}   // the arbiter sequence mode sets it per flight
// ---------------------------------------------------------------- online arbiter (sequence mode)
// Weight w_s on the learned forecast at stage s, estimated across flights by discounted
// least squares on hindsight errors with n0 pseudo-flights at w0:
//   w_s = (S_dr + n0 m w0) / (S_dd + n0 m),  d = L - P,  r = y - P,  m = S_dd / N.
// shared = true: one weight from both stages (version 1); else one weight per stage.
struct Arbiter {
  bool on=false,shared=false;double lam=.98,n0=2.,w0=.5;
  double Sdd[2]={0,0},Sdr[2]={0,0},N=0;
  double L[2]={NAN,NAN},P[2]={NAN,NAN},w[2]={NAN,NAN};   // this flight
  double weight(int s)const{
    if(N<=0)return w0;
    const double m=Sdd[s]/N;
    return std::clamp((Sdr[s]+n0*m*w0)/std::max(Sdd[s]+n0*m,1e-12),0.,1.);
  }
  void update(const double y[2]){
    for(int s=0;s<2;++s){
      Sdd[s]*=lam;Sdr[s]*=lam;
      for(int k=0;k<2;++k)if(shared||k==s){const double d=L[k]-P[k];Sdd[s]+=d*d;Sdr[s]+=d*(y[k]-P[k]);}
    }
    N=lam*N+1;
  }
} arb;
std::ofstream arbLog;
const char* onlyEvent=nullptr;   // sequence mode: fly this event only
int switchFor(int seed){
  if(family()=="early")return 800+int(std::mt19937(991300+seed)()%351);   // 800-1150 ms
  if(family()=="late")return 1750+int(std::mt19937(991300+seed)()%201);   // 1750-1950 ms
  return switchAt(seed);
}
// Gate perception error (families perc5, perc10, perc20, shrink; -DOOD only).
// The planner sees each post's lateral position with an error; scoring keeps
// the true gate. stage 0 = preflight planning, 1 = 1.45 s, 2 = 1.70 s.
// perc<N>: static per-post error N(0, N mm). shrink: 20 -> 10 -> 5 mm.
// shrink10: 10 -> 5 -> 2.5 mm. jitter10: independent 10 mm error at each stage.
bool perceptionFamily(){
  const auto& f=family();
  return f=="perc5"||f=="perc10"||f=="perc20"||f=="shrink"||f=="shrink10"||f=="jitter10";
}
double perceptionError(int seed,int post,int stage){
  if(!perceptionFamily())return 0;
  std::mt19937 rng(565600+seed);
  std::normal_distribution<double> n;
  const double z[2]={n(rng),n(rng)};
  const auto& f=family();
  if(f=="shrink")return .020*z[post]*(stage==0?1.:stage==1?.5:.25);
  if(f=="shrink10")return .010*z[post]*(stage==0?1.:stage==1?.5:.25);
  if(f=="jitter10"){
    // A fresh, equally poor estimate at every stage: the estimate moves but does not improve.
    if(stage==0)return .010*z[post];
    std::mt19937 r2(565600+seed+7919*stage);
    std::normal_distribution<double> m;
    const double w[2]={m(r2),m(r2)};
    return .010*w[post];
  }
  return .001*std::stod(f.substr(4))*z[post];
}
Gate perceived(const Gate& g,int seed,int stage){
  Gate h=g;
  for(int j=0;j<2;++j)h[j].center.y()+=perceptionError(seed,j,stage);
  return h;
}
double magnitudeFor(int seed){
  std::mt19937 rng(711400+seed);
  if(family()=="strong")return std::uniform_real_distribution<double>(.33,.45)(rng);
  if(family()=="weak")return std::uniform_real_distribution<double>(.05,.12)(rng);
  return magnitude(seed);
}


int release(const std::vector<int>& times,int i,int delay,bool ramp){
  int inc=ramp?(delay*std::clamp(i-120,0,100)+99)/100:(i>=120?delay:0);
  return times.at(i)+inc;
}
#include "../links/horizon.h"
#ifdef MODEL
#include "model.h"
#include "prior.h"
std::ofstream modelLog;
#endif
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
  const int change=switchFor(seed);

  const double w=(pos?1.:-1.)*magnitudeFor(seed);
  // Continuous gust: Ornstein-Uhlenbeck force, std 0.08 N, time constant 150 ms.
  std::vector<double> gust(4001,0.);
  if(family()=="gust"){
    std::mt19937 g(424200+13*seed+31*int(event[0])+int(event.size()));
    std::normal_distribution<double> n;
    double v=0;
    for(int k=0;k<=4000;++k){v+=-v/150.+.08*std::sqrt(2./150.)*n(g);gust[k]=v;}
  }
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
    if(family().empty()){
      if(ms==change)quad.setExternalForce(Vec(0,after,0));
    }else{
      double f=ms>=change?after:before;
      if(family()=="ramp")f=before+(after-before)*std::clamp((ms-change)/500.,0.,1.);
      quad.setExternalForce(Vec(0,f+gust[ms],0));
    }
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
        const Gate seen=perceived(gate,seed,stage+1);   // the true gate unless a perception family is set
        if(stage==0)truth=state.x;
        Points old=points;
        auto start=std::chrono::steady_clock::now();
        x[stage]=sense(ms,next,obs,ages,corrections,estimator,points,anchor,seen,plan.a);
#ifdef LIVE
        canonical(x[stage]);
#ifdef MODEL
        if(rule=="hybrid"){
          // Learned tracking term (as twice) plus the exact geometric term: the
          // anchor's reference imbalance under the current gate estimate minus
          // that under the preflight estimate it was planned for. The term is
          // exactly 0 when the estimate does not change, so hybrid == twice there.
          const Gate pre=perceived(gate,seed,0);
          auto imbalance=[&](const Gate& g){Cubic c{anchor};return 500.*(gap(c,g[1])-gap(c,g[0]));};
          const double geo=imbalance(seen)-imbalance(pre);
          double moved;
          if(stage==0){
            plan.bias1=first(x[stage])+geo;
            moved=plan.a=apply(points,seen,0,-plan.bias1/gain1);
          }else{
            plan.bias2=second(x[stage])+gain1*plan.a+geo;
            moved=plan.b=apply(points,seen,1,-plan.bias2/gain2);
          }
          modelLog<<seed<<','<<prof<<','<<event<<','<<control<<','<<rule<<','<<stage<<','
                  <<(stage?plan.bias2:plan.bias1)<<','<<geo<<",nan,"<<moved<<','<<model::recentAge(ages)<<','
                  <<correction<<",0,"<<std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()
                  <<",nan\n";
        }else
        if(rule=="blend"){
          // Convex blend of the hybrid (learned) forecast L and the filtered physics
          // forecast P at both stages: bias = w*L + (1-w)*P, w from env BLEND_W.
          // w = 1 reproduces hybrid and w = 0 reproduces modelf_twice exactly.
          // Log: d0 = L, d1 = P, bias_mm = the blended forecast that was applied.
          // Per-stage weights: BLEND_W1 / BLEND_W2 override BLEND_W for stage 1 / 2.
          auto weight=[](const char* own){
            const char* s=std::getenv(own);
            if(!s)s=std::getenv("BLEND_W");
            if(!s)throw std::runtime_error("blend needs BLEND_W");
            return std::stod(s);
          };
          double w;
          if(arb.on)w=arb.weight(stage);
          else{
            static const double w1=weight("BLEND_W1"),w2=weight("BLEND_W2");
            w=stage?w2:w1;
          }
          const Gate pre=perceived(gate,seed,0);
          auto imbalance=[&](const Gate& g){Cubic c{anchor};return 500.*(gap(c,g[1])-gap(c,g[0]));};
          const double geo=imbalance(seen)-imbalance(pre);
          const double L=stage==0?first(x[stage])+geo:second(x[stage])+gain1*plan.a+geo;
          model::Snapshot snap{&filter,&cmd,ms,correction,model::recentAge(ages)};
          snap.correction_past=corrections.size()>60?corrections[corrections.size()-61]:NAN;
          const Predictor sm=model::smoothFilter(obs,next,points,model::filterK());
          model::Snapshot s2=snap;s2.filter=&sm;
          const model::Prediction pred=model::rollout(s2,points,seen);
          const double P=pred.bias_mm();
          const double bias=w*L+(1.-w)*P;
          arb.L[stage]=L;arb.P[stage]=P;arb.w[stage]=w;
          (stage?plan.bias2:plan.bias1)=bias;
          const double moved=apply(points,seen,stage,-bias/(stage?gain2:gain1));
          (stage?plan.b:plan.a)=moved;
          modelLog<<seed<<','<<prof<<','<<event<<','<<control<<','<<rule<<','<<stage<<','
                  <<bias<<','<<L<<','<<P<<','<<moved<<','<<snap.age_ms<<','<<correction<<','
                  <<pred.steps<<','<<std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()
                  <<','<<pred.min_mm()<<'\n';
        }else
        if(rule=="center"||rule.rfind("model",0)==0||rule.rfind("prior",0)==0){
          const bool filt=rule=="modelf"||rule=="modelf_twice";
          // Model-based rules read only the predictor, own command, correction and ages.
          model::Snapshot snap{&filter,&cmd,ms,correction,model::recentAge(ages)};
          snap.correction_past=corrections.size()>60?corrections[corrections.size()-61]:NAN;
          double bias=0,emin=0,d0=NAN,d1=NAN,moved=0;
          int rollouts=0;
          bool act=false;
          auto log=[&](const string& name){
            modelLog<<seed<<','<<prof<<','<<event<<','<<control<<','<<name<<','<<stage<<','
                    <<bias<<','<<d0<<','<<d1<<','<<moved<<','<<snap.age_ms<<','<<correction<<','
                    <<rollouts<<','<<std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()
                    <<','<<emin<<'\n';
          };
          if(rule.rfind("prior",0)==0){
            prior::Expected e;
            act=true;
            if(rule=="prior_search")moved=prior::search(snap,points,seen,stage,&e);
            else{
              e=prior::expect(snap,points,seen,prior::scenarios(snap,rule=="prior_detect"));
              moved=apply(points,seen,stage,-e.bias_mm/(stage?gain2:gain1));
            }
            bias=e.bias_mm;emin=e.min_mm;rollouts=e.rollouts;
          }else{
            model::Prediction pred;
            act=rule=="model_search"||((rule=="model"||rule=="modelf")&&stage==0)||rule=="model_twice"||rule=="modelf_twice";
            if(rule=="model_search")moved=model::search(snap,points,seen,stage,&pred);
            else{
              if(filt){
                const Predictor sm=model::smoothFilter(obs,next,points,model::filterK());
                model::Snapshot s2=snap;s2.filter=&sm;
                pred=model::rollout(s2,points,seen);
              }else pred=model::rollout(snap,points,seen);
              if(act)moved=apply(points,seen,stage,-pred.bias_mm()/(stage?gain2:gain1));
            }
            bias=pred.bias_mm();emin=pred.min_mm();d0=pred.d[0];d1=pred.d[1];rollouts=pred.steps;
          }
          if(act){
            (stage?plan.bias2:plan.bias1)=bias;
            (stage?plan.b:plan.a)=moved;
          }
          log(rule);
          if(rule=="center"){
            // Prediction only: filtered starts for window selection (training maps).
            for(int K:{3,6,12,24}){
              const Predictor sm=model::smoothFilter(obs,next,points,K);
              model::Snapshot s2=snap;s2.filter=&sm;
              const auto p=model::rollout(s2,points,seen);
              bias=p.bias_mm();emin=p.min_mm();d0=p.d[0];d1=p.d[1];rollouts=p.steps;
              log("center_f"+std::to_string(K));
            }
            // Prediction only: the same snapshot under the switching prior.
            auto e=prior::expect(snap,points,seen,prior::scenarios(snap));
            bias=e.bias_mm;emin=e.min_mm;d0=d1=NAN;rollouts=e.rollouts;
            log("center_prior");
            e=prior::expect(snap,points,seen,prior::scenarios(snap,true));
            bias=e.bias_mm;emin=e.min_mm;rollouts=e.rollouts;
            log("center_prior_detect");
          }
        }else
#endif
        decide(rule,stage,x[stage],seen,pool,points,plan);
#else
        if(stage==0 && index<7){
          points=pool.at(index);
          plan.id=index;
          plan.a=direction(seen)*1000.*(points(1,9)-anchor(1,9))/.6;
        }
        if(stage==1 && index>=7)plan.b=apply(points,seen,1,index==7?100.:-100.);
#endif
        double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
        (stage?plan.us2:plan.us1)=us;
        // A new gate estimate can make the unchanged path infeasible for it;
        // then only the splice continuity is asserted.
        if(!perceptionFamily()||valid(old,seen))check(old,points,seen,stage);
        else{
          if((old.leftCols(9+stage)-points.leftCols(9+stage)).norm()>1e-10
             ||(old.rightCols(3)-points.rightCols(3)).norm()>1e-10)throw std::logic_error("splice");
          for(int k=0;k<=2;++k)
            if((Cubic{old}.at(1.5+.25*stage,k)-Cubic{points}.at(1.5+.25*stage,k)).norm()>1e-9)
              throw std::logic_error("lost continuity");
        }
      }
      if(filter.ready()){
        const auto pred=forecast(filter,ms*.001,"quadratic");
        ctrl.setPosition(pred.p);ctrl.setVelocity(pred.v);
        const double t=(ms-ms%10)*.001;
        Vec target=b.at(t);
        target.y()-=correction/KX;
        ctrl.calculateControl(target,b.at(t,1),b.at(t,2),0,0,Vec(KX,KX,6.2),Vec(KV,KV,4.));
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
#ifdef BLEND
  if(arb.on&&rule=="blend"){
    // Post-pass measurement error of the gate (mm of B; env ARB_YNOISE = sd, ARB_YBIAS = offset):
    // B = 500 (g1 - g0) moves one-for-one with the gate's lateral position error.
    static std::mt19937 targetGen(424242);
    static const double yNoise=std::getenv("ARB_YNOISE")?std::stod(std::getenv("ARB_YNOISE")):0.,
                        yBias=std::getenv("ARB_YBIAS")?std::stod(std::getenv("ARB_YBIAS")):0.;
    double B=500.*(actual[1]-actual[0])+yBias;
    if(yNoise>0)B+=yNoise*std::normal_distribution<double>(0.,1.)(targetGen);
    const double y[2]={B-gain2*plan.b-gain1*plan.a,B-gain2*plan.b};
    arbLog<<family()<<','<<seed<<','<<event<<','<<arb.w[0]<<','<<arb.w[1]<<','<<actual[0]<<','<<actual[1]<<','
          <<plan.a<<','<<plan.b<<','<<arb.L[0]<<','<<arb.P[0]<<','<<arb.L[1]<<','<<arb.P[1]<<','
          <<crosses<<','<<inside<<','<<cross_ms<<','<<minz<<'\n';
    arb.update(y);
  }
#endif
  return index;
}
void task(int seed,const std::map<string,std::vector<int>>& profiles){
  std::mt19937 gen(79999+seed);
  std::uniform_real_distribution<double> u(0.,1.);
  double speed=2.25+.95*u(gen),sign=u(gen)<.5?1:-1;
  double r=.22+.19*u(gen),s=.24+.15*u(gen);
  double y=sign*(.26+.27*u(gen)),spare=.025+.08*u(gen);
  Gate gate{{{Vec(0,y,2.),r},{Vec(0,y-sign*(2*body+r+s+spare),2.),s}}};
  const Gate seen=perceived(gate,seed,0);   // planner's preflight view (the true gate by default)
  Points q(3,knots+3),ego;
  for(int i=0;i<q.cols();++i)q.col(i)=Vec(speed*((i-1)*knot-2.),0.,2.);
  bool ok=rebound(q,seen,ego,0);
  Pick base;
  if(ok)base=choose(q,ego,seen,Query{"raw","zero",0.,0.});
  Pool pool;
  if(base.accepted)pool=lateRoutes(base.q,seen);
  Points source=base.accepted?base.q:q;
  const int primary=pool.size();
  if(seed>=3701 && pool.empty()){
    // Before flight only. Leave the first/last three control points untouched.
    Points guide=q;
    // Midpoint of the seen inner post edges (equals y-sign*(body+r+spare/2) without error).
    double center=perceptionFamily()?.5*((seen[0].center.y()-sign*r)+(seen[1].center.y()+sign*s))
                                    :y-sign*(body+r+spare*.5);
    for(int i=3;i<16;++i){
      double z=std::min(1.,std::min(i-2,16-i)/6.);
      guide(1,i)=center*z*z*z*(10+z*(-15+6*z));
    }
    source=guide;
    pool=lateRoutes(guide,seen);
  }
  // The inherited brake tail moves CP20, which changes the terminal state at 5 s.
  // Restore the last three knots, leaving the executed [0,4] s unchanged.
  std::vector<int> dropped;
  for(auto& item:pool)if(item.first>=4){
    auto& qslow=item.second;
    qslow(0,19)=source(0,19)-.16;
    qslow(0,20)=source(0,20);
    if(!valid(qslow,seen)){
      if(!perceptionFamily())throw std::logic_error("brake tail");
      dropped.push_back(item.first);   // braking branches are unused by the rules flown here
    }
  }
  for(int id:dropped)pool.erase(id);
  int count=pool.size();
  for(const auto& p:pool){
    Cubic b{p.second};
    for(int j=0;j<2;++j){
      auto col=seen[j];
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
#ifdef OOD
  if(perceptionFamily()){
    percLog<<seed<<','<<family()<<','<<perceptionError(seed,0,0)<<','<<perceptionError(seed,1,0)<<','
           <<width(seen)<<','<<width(gate)<<','<<pool.empty()<<'\n';
    if(pool.empty())return;   // no feasible route for the seen gate: refuse to fly (all rules alike)
  }
#endif
  if(pool.empty())throw std::logic_error("empty action set");
  const int c=((seed-7001)%3)*50;
#ifdef SCREEN
  const bool go=admit(gate,minimum_mm);
  launches<<seed<<','<<width(gate)*500<<','<<go<<'\n';
  if(go)
#endif
  for(const auto& d:profiles)for(auto event:{"steady","flip","quiet","onset","stop","other"}){
    if(onlyEvent&&string(event)!=onlyEvent)continue;
#ifdef LIVE
#ifdef SCREEN
    for(auto rule:{"twice"})
#elif defined(MODEL)
#ifdef BLEND
    for(auto rule:{"blend"})
#elif defined(FILT)
    for(auto rule:{"center","twice","model","model_twice","modelf","modelf_twice"})
#elif defined(OOD)
    for(auto rule:{"center","once","twice","model","model_twice","prior_detect","hybrid"})
#elif defined(DETECT)
    for(auto rule:{"center","twice","prior_detect"})
#elif defined(PRIOR)
    for(auto rule:{"center","twice","model_twice","prior","prior_search"})
#else
    for(auto rule:{"center","once","twice","model","model_twice","model_search"})
#endif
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
  maps<<','<<switchFor(seed)<<','<<magnitudeFor(seed)<<'\n';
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
  if(family()=="soft"){KX=4.0;KV=2.8;}   // slower lateral loop, same damping ratio ~0.7
  if(!family().empty())std::cerr<<"OOD family "<<family()<<" KX="<<KX<<" KV="<<KV<<std::endl;
  int begin=std::stoi(argv[1]),end=std::stoi(argv[2]);
  data.open(dir+"/samples.csv");maps.open(dir+"/maps.csv");
  if(!data||!maps)return 3;
  trace.open(dir+"/routes.csv");
#ifdef OOD
  percLog.open(dir+"/perception.csv");
  percLog<<std::setprecision(13)<<"seed,family,err0_pre,err1_pre,seen_width,true_width,refused\n";
#endif
#ifdef MODEL
  modelLog.open(dir+"/model.csv");
  if(!modelLog)return 7;
  modelLog<<std::setprecision(13)<<"seed,profile,event,C,rule,stage,bias_mm,d0,d1,moved,age_ms,correction,steps,us,emin_mm\n";
#endif
  if(!trace)return 4;
  trace<<std::setprecision(13)<<"seed,action,side,gap,time,nx,ny,speed,ax0,ay0,ax1,ay1,ax2,ay2,ax3,ay3,ax4,ay4\n";
  startEgo(argc,argv);
  data<<std::setprecision(13)<<"seed,profile,event,C,rule,action,id,a,b,bias1,bias2,us1,us2,g0,g1,cross_ms,crosses,inside,prefix,zmin,x1450,y1450,rmse,ref0,ref1";
  for(int k:{1,2})for(int j=0;j<46;++j)data<<",s"<<k<<"_"<<j;
  data<<'\n';
  maps<<std::setprecision(13)<<"seed,speed,y0,r0,y1,r1,width,ego,initial,branches,primary,sign,change_ms,force\n";
#ifdef BLEND
  if(const char* seqPath=std::getenv("ARB_SEQ")){
    // Sequence mode: fly the listed flights in order with the online arbiter.
    // rows: family,seed,event (family "none" = in-distribution). Env ARB_LAM, ARB_N0, ARB_SHARED=1.
    arb.on=true;
    if(const char* e=std::getenv("ARB_LAM"))arb.lam=std::stod(e);
    if(const char* e=std::getenv("ARB_N0"))arb.n0=std::stod(e);
    arb.shared=std::getenv("ARB_SHARED")&&string(std::getenv("ARB_SHARED"))=="1";
    std::cerr<<"arbiter lam="<<arb.lam<<" n0="<<arb.n0<<" shared="<<arb.shared<<" K="<<model::filterK()<<std::endl;
    arbLog.open(dir+"/arbiter.csv");
    arbLog<<std::setprecision(13)<<"family,seed,event,w1,w2,g0,g1,a,b,L1,P1,L2,P2,crosses,inside,cross_ms,zmin\n";
    std::ifstream in(seqPath);
    if(!in)return 8;
    const double kx=KX,kv=KV;
    string line,fam,ev;
    while(std::getline(in,line)){
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream z(line);int seed;
      if(!(z>>fam>>seed>>ev))continue;
      familySlot()=fam=="none"?"":fam;
      if(family()=="soft"){KX=4.0;KV=2.8;}else{KX=kx;KV=kv;}
      onlyEvent=ev.c_str();
      task(seed,bank.at(seed));
    }
    arbLog.close();data.close();maps.close();stopEgo();
    return 0;
  }
#endif
  for(int i=begin;i<=end;++i){
    task(i,bank.at(i));
    if(i%10==0){std::cerr<<i<<std::endl;data.flush();maps.flush();}
  }
#ifdef MODEL
  modelLog.close();
#endif
  data.close();maps.close();stopEgo();
}
