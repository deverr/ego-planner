#pragma once
#include "../online/selector.h"
#include <map>
namespace clearance {
using Pool=std::map<int,Points>;
// With positive forward derivative there is a unique x=0 crossing.
inline double plane(const Points& q){
  Cubic b{q};
  double lo=0.,hi=4.;
  for(int i=0;i<38;++i){
    double mid=.5*(lo+hi);
    if(b.at(mid).x()<0)lo=mid;else hi=mid;
  }
  return .5*(lo+hi);
}
inline bool valid(const Points& q,const Gate& gate){
  Cubic path{q};
  if(!path.feasible()||path.at(4).x()<=0)return false;
  double y=path.at(plane(q)).y();
  if((y-gate[0].center.y())*(y-gate[1].center.y())>=0)return false;
  for(const auto& col:gate){
    const double t=path.closest(col);
    if(t<1.5||t>2.5||std::sqrt(path.distance2(t,col))-body-col.radius<.001)return false;
  }
  return true;
}
inline Pool candidates(const Points& q,const Gate& gate){
  Pool pool;
  if(valid(q,gate))pool.emplace(0,q);
  const auto& c=gate[0];
  double sign=c.center.y()>gate[1].center.y()?1.:-1.;
  double width=std::abs(c.center.y()-gate[1].center.y())-2*body-c.radius-gate[1].radius;
  constexpr double lag[]={.06,.18,.36,.54,.66,.72,.72,.66,.54,.36,.18,.06};
  constexpr double lateral[]={.35,.80,1.,1.,.80,.35};
  for(int slow=0;slow<2;++slow){
    Points base=q;
    if(slow)for(int i=0;i<12;++i)base(0,8+i)-=lag[i];
    if(!Cubic{base}.feasible())continue;
    const double t=plane(base),y=Cubic{base}.at(t).y();
    Points offset=base;
    for(int i=0;i<6;++i)offset(1,8+i)+=lateral[i];
    double gain=Cubic{offset}.at(t).y()-y;
    if(gain<.1)continue;
    for(int j=0;j<3;++j){
      const double target=c.center.y()-sign*(c.radius+body+width*(.5+.32*(j==1?-1:j==2?1:0)));
      Points b=base+(offset-base)*((target-y)/gain);
      if(valid(b,gate))pool.emplace(1+slow*3+j,b);
    }
  }
  return pool;
}
}
