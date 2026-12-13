#pragma once
#include <chrono>
std::ofstream timing;
inline double clearanceScore(const Snapshot& s,const Cubic& b,const Column& col) {
  const double t=b.closest(col);
  const Vec toward=col.center-b.at(t),n=toward.normalized();
  const double gap=toward.norm()-body-col.radius;
  double x[149]={b.at(t,1).norm(),t,gap,n.x(),n.y()};
  size_t i=5;
  for(int j=0;j<5;++j){
    Vec a=b.at(t-.25*j,2);
    x[i++]=n.dot(a);
    x[i++]=n.dot(a.cwiseAbs().cwiseProduct(a));
  }
  const auto& f=s.f;
  const double ages[]={f.mean,f.age,f.recent,f.frac};
  for(double a:ages){
    x[i++]=a;
    for(int k=0;k<15;++k)x[i++]=x[k]*a;
  }
  auto add=[&](double v){
    x[i++]=v;
    for(double a:ages)x[i++]=v*a;
    x[i++]=v*t;
    x[i++]=v*x[0];
  };
  for(const auto& e:{f.dp,f.dv,f.meanp,f.meanv})add(n.head<2>().dot(e.head<2>()));
  for(double h:{s.shortForce,s.longForce,s.control,s.prev,s.older,s.oldest})add(n.y()*h);
#ifdef FOREST
  #include "forest.inc"
  if(i!=149)throw std::logic_error("tree model dimension");
  for(const auto& tree:trees){
    int j=0;
    while(!tree[j].leaf){
      const auto& node=tree[j];
      j=x[node.feature]<=node.threshold?node.left:node.right;
    }
    loss+=tree[j].value;
  }
  return gap-loss;
#else
  #include "ridge.inc"
  if(i!=sizeof(w)/sizeof(w[0]))throw std::logic_error("model dimension");
  return gap-std::inner_product(x,x+i,w,intercept);
#endif
}
inline Choice decide(const Snapshot& s,const Gate& g,const Pool& pool){
  Choice best;
  std::map<int,double> score;
  for(const auto& p:pool) {
    Cubic b{p.second};
    double a=std::min(clearanceScore(s,b,g[0]),clearanceScore(s,b,g[1]));
    score.emplace(p.first,a);
    best.score=std::max(best.score,a);
  }
  for(auto p:score)if(p.second>=best.score-1e-9)return {p.first,p.second};
  throw std::logic_error("invalid pool");
}
