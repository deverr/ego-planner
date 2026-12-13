// Adapter for the upstream GCOPTER solver. Axis-aligned convex corridors
// represent the known gate. No future gate or future disturbances are supplied.
#include "reference.h"
#include "gcopter/geo_utils.hpp"
#include "gcopter/gcopter.hpp"
using Optimizer=gcopter::GCOPTER_PolytopeSFC;
static Eigen::MatrixX4d box(double left,double right,double low,double high){
  Eigen::MatrixX4d h(6,4);
  h<<1,0,0,-right, -1,0,0,left, 0,1,0,-high, 0,-1,0,low,
     0,0,1,-2.25, 0,0,-1,1.75;
  return h;
}
bool gcPlan(double speed,const Gate& g,int mode, Reference& out){
  const int i=g[0].center.y()<g[1].center.y()?0:1;
  double lo=g[i].center.y()+body+g[i].radius,hi=g[1-i].center.y()-body-g[1-i].radius;
  const double mid=(lo+hi)/2;
  Eigen::Matrix3d head,tail;
  head<<-2*speed,speed,0, 0,0,0, 2,0,0;
  tail=head;tail(0,0)=2*speed;
  Trajectory<5> t;
  if(mode==1){
    minco::MINCO_S3NU solver;
    solver.setConditions(head,tail,2);
    Eigen::Matrix3Xd via(3,1);via<<0,mid,2;
    solver.setParameters(via,Eigen::Vector2d(2.,2.));
    solver.getTrajectory(t);
  }else{
    // A narrow central polytope extends beyond both inflated obstacles.
    if(mode==2){double half=.30*(hi-lo);lo=mid-half;hi=mid+half;}
    Optimizer::PolyhedraH h={box(-9,-.80,-2,2),box(-1.10,1.10,lo+.001,hi-.001),box(.80,9,-2,2)};
    Optimizer opt;
    Eigen::VectorXd bound(5),weight(5),physics(6);
    bound<<4.3,2.8,.28,3.,13.;
    weight<<1e6,1e4,1e4,1e4,1e4;
    physics<<.98,9.81,.05,.05,.0212,.0001;
    if(!opt.setup(10.,head,tail,h,INFINITY,.001,24,bound,weight,physics))return false;
    out.cost=opt.optimize(t,1e-5);
    if(!std::isfinite(out.cost))return false;
  }
  out.seconds=t.getTotalDuration();
  if(!(out.seconds>1. && out.seconds<=7.))return false;
  // Sample on the physics clock. The final interval is shorter than one ms.
  const int n=int(std::ceil(1000*out.seconds-1e-8));
  out.samples.reserve(n+1);
  for(int j=0;j<=n;++j){
    double s=std::min(.001*j,out.seconds);
    out.samples.push_back({t.getPos(s),t.getVel(s),t.getAcc(s)});
  }
  return true;
}
