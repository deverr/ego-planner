#pragma once
#include <chrono>
// 'Seen' contains delivered measurements only. True position stays in the logger.
inline double loss(const string& arm,const Seen& f,const Cubic& b,const Column& col){
  const double t=b.closest(col);
  const Vec toward=col.center-b.at(t),n=toward.normalized();
  double x[100]={b.at(t,1).norm(),t,toward.norm()-body-col.radius,n.x(),n.y()};
  size_t i=5;
  for(int j=0;j<5;++j){
    const Vec a=b.at(t-.25*j,2);
    x[i++]=n.dot(a);
    x[i++]=n.dot(a.cwiseAbs().cwiseProduct(a));
  }
  const size_t base=i;
  const double ages[]={f.mean,f.age,f.recent,f.frac};
  for(double v:ages){
    x[i++]=v;
    for(size_t k=0;k<base;++k)x[i++]=v*x[k];
  }
  for(const auto& e:{f.dp,f.dv,f.meanp,f.meanv}){
    const double h=n.head<2>().dot(e.head<2>());
    x[i++]=h;
    for(double v:ages)x[i++]=v*h;
  }
  #include "coeff.inc"
  throw std::logic_error("bad controller");
}
struct Choice{int id=-1;double score=-1e10;};
inline Choice selectRoute(const string& arm,const Seen& f,const Gate& gate,const Pool& pool){
  Choice best;
  for(const auto& entry:pool){
    Cubic b{entry.second};
    double score=1e9;
    for(const auto& c:gate){
      double gap=std::sqrt(b.distance2(b.closest(c),c))-body-c.radius;
      score=std::min(score,gap-loss(arm,f,b,c));
    }
    if(score>best.score+1e-9)best={entry.first,score};
  }
  return best;
}
