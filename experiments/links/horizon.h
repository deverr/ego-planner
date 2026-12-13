#pragma once
// Simulation-only sensitivity analysis. Keep the shared KF implementation intact.
State forecast(const Predictor& filter,double now,const string& variant){
  const double stamp=filter.stamp(), age=now-stamp;
  if(age<=.1200001 || variant=="original")return filter.predict(now);
  if(age>.260001)throw std::logic_error("outside tested delay range");
  State edge=filter.predict(stamp+.120);
  if(variant=="clip")return edge;
  const double rest=age-.120;
  edge.t=now;
  edge.p+=rest*edge.v;
  if(variant=="coast")return edge;
  if(variant!="quadratic")throw std::logic_error("unknown variant");
  // KF10 velocity is affine in horizon. Recover its already limited slope.
  const Vec a=(edge.v-filter.predict(stamp+.060).v)/.060;
  edge.p+=.5*rest*rest*a;
  edge.v+=rest*a;
  return edge;
}
int maxClearance(const Pool& pool,const Gate& gate){
  double best=-1e5;
  int id=-1;
  for(const auto& route:pool){
    Cubic b{route.second};
    double g=1e5;
    for(const auto& col:gate){
      double t=b.closest(col);
      g=std::min(g,(col.center-b.at(t)).norm()-body-col.radius);
    }
    if(g>best+1e-10){best=g;id=route.first;}
  }
  return id;
}
