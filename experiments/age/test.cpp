#include "bench.h"
#include <cassert>
int main() {
  for(auto m:methods) {
    Predictor f(mode(m));
    assert(!f.ready());
    for(int i=0;i<100;++i) {
      const double t=.005*i;
      const V v(1,2,-3);
      assert(f.observe({t,t*v,v}));
      assert(!f.observe({t,V::Zero(),V::Zero()}));
      assert(!f.observe({t-.001,V::Zero(),V::Zero()}));
      assert(!f.observe({t+.001,V::Constant(NAN),V::Zero()}));
      assert((f.predict(t).p-t*v).norm()<1e-9);
      assert((f.predict(t-.001).p-t*v).norm()<1e-9);
      assert(f.predict(t+.121).t==t);
      auto a=f.predict(t+.05);
      assert((a.v-v).norm()<1e-9);
      assert((a.p-(m=="raw"?t:t+.05)*v).norm()<1e-9);
    }
    f.reset();
    assert(!f.ready());
  }
  Predictor f(Mode::Multi),rot(Mode::Multi);
  Eigen::Matrix3d r=Eigen::AngleAxisd(.8,V::UnitY()).matrix();
  for(int i=0;i<=1000;++i) {
    double t=i*.005;
    V a(.7,-1,.3);
    f.observe({t,.5*t*t*a,t*a});
    rot.observe({t,.5*t*t*r*a,t*r*a});
    for(double h:{.01,.025,.05,.08,.12}) {
      assert((rot.predict(t+h).v-r*f.predict(t+h).v).norm()<1e-7);
      assert((f.predict(t+h-1e-8).p-f.predict(t+h).p).norm()<1e-5);
      if(i==1000) assert((f.predict(t+h).v-(t+h)*a).norm()<.005);
    }
  }
  f.observe({6,V::Zero(),V::Zero()});
  assert(f.predict(6.1).v.isZero());
  Channel link(1,{"test",50,0});
  link.push(0,{0,V::Zero(),V::Zero()});
  Predictor d(Mode::Multi);
  link.deliver(49,d); assert(!d.ready());
  link.deliver(50,d); assert(d.ready() && d.stamp()==0);
  for(bool smooth:{false,true}) {
    Residual res(smooth);
    for(int i=0;i<200;++i) {
      const double t=i*.005;
      res.record(t,V::UnitX());
      if(i>=10) res.observe({t-.05,V::Zero(),V::Zero()});
    }
    assert(std::abs(res.correction(1.).x()-.7)<.001);
    assert(res.correction(1.2).isZero());
    res.reset();
    assert(res.correction(1.).isZero());
  }
  bool caught=false;
  try { mode("typo"); } catch (std::invalid_argument&) { caught=true; }
  assert(caught);
  std::cout<<"Predictor and channel checks passed.\n";
}
