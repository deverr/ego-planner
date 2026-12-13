#pragma once
#include "../decision/routes.h"
#include <chrono>
#include <vector>
#include <cmath>
using namespace clearance;
namespace recenter {
using Features=std::vector<double>;
inline void canonical(Features& x){
  for(double& a:x)a=std::abs(a)<1e-9?0.:static_cast<double>(static_cast<float>(a));
}
inline int direction(const Gate& g){return g[0].center.y()>g[1].center.y()?1:-1;}
inline double width(const Gate& g){
  return std::abs(g[0].center.y()-g[1].center.y())-2*body-g[0].radius-g[1].radius;
}
// Gate-only preflight filter. The reserve comes from independent maps.
inline bool admit(const Gate& g,double reserve_mm){
  return std::isfinite(reserve_mm) && reserve_mm>=0 && 500.*width(g)>reserve_mm;
}
inline double gap(const Cubic& b,const Column& col){
  return std::sqrt(b.distance2(b.closest(col),col))-body-col.radius;
}
inline Features geometry(const Points& p,const Gate& g,int j){
  Cubic b{p};
  const auto& col=g[j];
  const double t=b.closest(col);
  Vec n=(col.center-b.at(t)).normalized();
  Features x={gap(b,col),t,b.at(t,1).norm(),n.x(),direction(g)*n.y()};
  for(int i=0;i<5;++i){
    Vec a=b.at(t-.25*i,2);
    x.push_back(n.x()*a.x());
    x.push_back(n.y()*a.y());
  }
  canonical(x);
  return x;
}
inline int middle(const Pool& pool){
  if(pool.count(1))return 1;
  // Unusual geometries may admit only a different initial reference.
  return pool.begin()->first;
}
// Each coefficient is a control displacement in mm toward pillar 0.
// The first modified control index is 9 or 10, respectively.
inline Points shifted(const Points& base,const Gate& g,int stage,double mm){
  static constexpr double shape[][5]={{.6,1.,1.,.8,.35},{1.,1.6,1.6,1.,.4}};
  Points q=base;
  for(int k=0;k<5;++k)q(1,9+stage+k)+=.001*direction(g)*mm*shape[stage][k];
  return q;
}
inline double apply(Points& path,const Gate& g,int stage,double request){
  double cap=stage?100.:90.;
  double move=std::clamp(request,-cap,cap);
  if(std::abs(move)<1e-7)return 0;
  if(!valid(shifted(path,g,stage,move),g)){
    double lo=0.,hi=1.;
    for(int i=0;i<14;++i){
      double f=(lo+hi)*.5;
      if(valid(shifted(path,g,stage,move*f),g))lo=f;else hi=f;
    }
    move*=lo;
  }
  path=shifted(path,g,stage,move);
  return move;
}
inline void check(const Points& before,const Points& after,const Gate& g,int stage){
  if(!valid(after,g) || (before.leftCols(9+stage)-after.leftCols(9+stage)).norm()>1e-10
     || (before.rightCols(3)-after.rightCols(3)).norm()>1e-10)
    throw std::logic_error("infeasible splice");
  for(int k=0;k<=2;++k){
    double t=1.5+.25*stage;
    if((Cubic{before}.at(t,k)-Cubic{after}.at(t,k)).norm()>1.e-9)
      throw std::logic_error("lost continuity");
  }
}
struct Decision {
  double a=0,b=0,bias1=0,bias2=0,us1=0,us2=0;
  int id=-1;
};
#ifdef LIVE
#include "recenter.inc"
#include "online.h"
#endif
}
