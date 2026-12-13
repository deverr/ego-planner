#pragma once
#include "../retime/candidates.h"
#include <array>
namespace clearance {
inline Pool lateRoutes(const Points& initial,const Gate& gate,bool dense=false){
  Pool pool;
  if(valid(initial,gate))pool.emplace(0,initial);
  const auto& c=gate[0];
  const double sign=c.center.y()>gate[1].center.y()?1.:-1.;
  const double width=std::abs(c.center.y()-gate[1].center.y())-2*body-c.radius-gate[1].radius;
  constexpr double lag[]={.06,.18,.36,.54,.66,.72,.72,.66,.54,.36,.18,.06};
  constexpr double shift[]={.6,1.,1.,.8,.35};
  for(int brake=0;brake<2;++brake){
    Points base=initial;
    if(brake)for(int j=0;j<12;++j)base(0,9+j)-=lag[j];
    double t=plane(base),y=Cubic{base}.at(t).y();
    Points delta=Points::Zero(3,initial.cols());
    for(int j=0;j<5;++j)delta(1,9+j)=shift[j];
    double gain=Cubic{delta}.at(t).y();
    if(gain<.1)continue;
    constexpr double fractions[]={.5,.15,.85,.05,.325,.675,.95};
    for(int j=0;j<(dense?7:3);++j){
      double f=fractions[j];
      double target=c.center.y()-sign*(c.radius+body+f*width);
      Points b=base+delta*((target-y)/gain);
      if(!valid(b,gate))continue;
      bool same=false;
      for(const auto& z:pool)if((z.second-b).norm()<1.e-8)same=true;
      if(!same)pool.emplace(j<3?1+3*brake+j:7+4*brake+(j-3),b);
    }
  }
  for(auto& z:pool)for(int k=0;k<=2;++k)
    if((Cubic{z.second}.at(1.5,k)-Cubic{initial}.at(1.5,k)).norm()>1.e-9)
      throw std::logic_error("late branch is not C2");
  return pool;
}
}
