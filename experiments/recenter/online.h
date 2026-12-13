#pragma once
// Included in namespace recenter after model export. Pool and anchor are preflight.
// This function can read only the snapshot and known geometry.
inline int selectDiscrete(const Features& x,const Gate& g,const Pool& pool,bool geometryOnly,bool fast){
  double best=-1e9;int id=-1;
  for(const auto& item:pool){
    if(fast && item.first>=4)continue;
    double score=1e9;
    for(int j=0;j<2;++j){
      auto shape=geometry(item.second,g,j);
      Features side=x;
      side.insert(side.end(),shape.begin(),shape.end());
      score=std::min(score,1000.*shape[0]-(geometryOnly?0.:discrete(side)));
    }
    if(score>best+1e-7){best=score;id=item.first;}
  }
  return id<0?middle(pool):id;
}
inline void decide(const string& rule,int stage,const Features& x,const Gate& g,
                   const Pool& pool,Points& path,Decision& plan){
  if(stage==0){
    if(rule=="fixed"||rule=="tree"||rule=="fasttree"){
      plan.id=selectDiscrete(x,g,pool,rule=="fixed",rule=="fasttree");
      path=pool.at(plan.id);
    }else if(rule=="once" || rule=="twice"){
      plan.bias1=first(x);
      plan.a=apply(path,g,0,-plan.bias1/gain1);
    }else if(rule!="center")throw std::logic_error("unknown rule");
  }else if(rule=="twice"){
    plan.bias2=second(x)+gain1*plan.a;
    plan.b=apply(path,g,1,-plan.bias2/gain2);
  }
}
