#pragma once
#include "bridge.h"
#include <algorithm>
#include <string>
#include <numeric>
#include <stdexcept>

namespace clearance {
using std::string;
struct Query {
  string arm, rule;
  double h, fifo;
  double eval(double speed,const Vec& n,const std::array<Vec,5>& hist)const {
    if(rule=="zero"||rule=="ego")return 0.;
    if(rule.compare(0,3,"cm_")==0)return std::stoi(rule.substr(3))/100.;
    std::array<double,46> x{};
    int k=0;
    x[k++]=speed;
    if(rule!="envelope_geo")for(double z:{h,h*h,fifo,speed*h,speed*fifo})x[k++]=z;
    int start=k;
    for(const auto& a:hist)x[k++]=n.dot(a);
    for(const auto& a:hist)x[k++]=n.dot(a.cwiseAbs().cwiseProduct(a));
    if(rule!="envelope_geo")
      for(double z:{h,h*h,fifo})for(int i=0;i<10;++i)x[k++]=z*x[start+i];
    const std::string rule=this->rule=="mismatch"?"envelope":this->rule;
    #include "models.inc"
    throw std::invalid_argument("unknown frozen rule");
  }
};
// Direct cubic evaluation for the candidate scan. The selected trajectory
// is evaluated by EGO's UniformBspline in the control loop.
struct Cubic {
  const Points& q;
  Vec at(double t,int derivative=0) const {
    double z=t/knot;
    int i=std::max(0,std::min(knots-1,int(z)));
    double u=z-i,w=1-u;
    auto p=q.middleCols<4>(i);
    if(derivative==2)return (w*p.col(0)+(3*u-2)*p.col(1)+(1-3*u)*p.col(2)+u*p.col(3))/(knot*knot);
    if(derivative==1)return (-w*w*p.col(0)+(3*u*u-4*u)*p.col(1)+(1+2*u-3*u*u)*p.col(2)+u*u*p.col(3))/(2*knot);
    return (w*w*w*p.col(0)+(4-6*u*u+3*u*u*u)*p.col(1)+(1+3*u+3*u*u-3*u*u*u)*p.col(2)+u*u*u*p.col(3))/6.;
  }
  bool feasible()const {
    for(int i=1;i<q.cols();++i) {
      const Vec v=(q.col(i)-q.col(i-1))/knot;
      if(v.norm()>4.3 || v.x()<1. || std::abs(v.z())>1e-6)return false;
      if(i>1 && ((q.col(i)-2*q.col(i-1)+q.col(i-2))/(knot*knot)).norm()>2.8)return false;
    }
    return true;
  }
  double distance2(double t,const Column& c)const {
    return (at(t)-c.center).head<2>().squaredNorm();
  }
  double closest(const Column& c)const{
    constexpr int m=100;
    double dt=knot*knots/m, best=1.e30;
    int id=0;
    for(int i=0;i<=m;++i){
      double val=distance2(dt*i,c);
      if(val<best){best=val;id=i;}
    }
    double lo=std::max(0,id-1)*dt,hi=std::min(m,id+1)*dt;
    for(int k=0;k<36;++k) {
      double a=(2*lo+hi)/3,b=(lo+2*hi)/3;
      if(distance2(a,c)<distance2(b,c))hi=b;else lo=a;
    }
    return .5*(lo+hi);
  }
};
struct Pick {
  Points q;
  double scale=0,score=1e9,min_gap=0,max_req=0,slack=0;
  int accepted=0;
};
inline Pick choose(const Points& seed,const Points& ego,const Gate& gate,const Query& model){
  Pick pick;
  // Stay on EGO's chosen side. Preserve both end states and the splice.
  for(int j=0;j<=64;++j){
    if(model.rule=="ego" && j!=50)continue;
    double scale=j*.02;
    Points q=j==50?ego:Points(seed+scale*(ego-seed));
    Cubic b{q};
    if(model.rule!="ego"&&!b.feasible())continue;
    double gap=1e9,req=0,slack=1e9;
    bool ok=true;
    for(auto& col:gate){
      double t=b.closest(col);
      Vec toward=col.center-b.at(t);toward.z()=0;
      double g=toward.norm()-body-col.radius;
      if(model.rule!="ego"&&(g<0.001||t<1||t>4)){ok=false;break;}
      double m=0;
      if(model.rule!="ego"){
        std::array<Vec,5> hist;
        for(int k=0;k<5;++k)hist[k]=b.at(t-.25*k,2);
        m=model.eval(b.at(t,1).head<2>().norm(),toward.normalized(),hist);
        if(g<m+.001){ok=false;break;}
      }
      gap=std::min(gap,g);req=std::max(m,req);slack=std::min(slack,g-m);
    }
    if(!ok)continue;
    ++pick.accepted;
    double cost=0;
    // Length of the control polygon is a convex upper bound on arc length.
    for(int i=1;i<q.cols();++i)cost+=(q.col(i)-q.col(i-1)).norm();
    if(cost<pick.score){
      pick.q=q;pick.scale=scale;pick.score=cost;
      pick.min_gap=gap;pick.max_req=req;pick.slack=slack;
    }
  }
  return pick;
}
} // namespace clearance
