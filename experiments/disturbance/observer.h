#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
#include <stdexcept>
// No access to simulator state. A 1 ms actuator model runs from command history.
// Cumulative impulses are indexed on the 200 Hz odometry source clock.
class LateralObserver {
  double force=0,rate=0,accel=0,impulse=0,drag=0,estimate=0;
  std::vector<double> commandIntegral{0.},momentum;
  static constexpr double dt=.005,mass=.98;
  int used=-1;
  double fast=0;
 public:
  static double cap(double v){return std::clamp(v,-.35,.35);}
  void command(double fy,int end_ms){
    // Small-angle attitude response with the nominal rotor time constant.
    double jerk=30.*((fy-force-.07*rate)/.00264-accel);
    accel+=jerk*.001;
    rate+=accel*.001;
    force+=rate*.001;
    impulse+=force*.001;
    if(end_ms%5==0)commandIntegral.push_back(impulse);
  }
  void observe(int source,double vy,double speed){
    if(source!=int(momentum.size())||source>=int(commandIntegral.size()))
      throw std::logic_error("unexpected odometry source index");
    drag+=.1*3.14159265*.26*.26*speed*vy*dt;
    momentum.push_back(mass*vy+drag);
  }
  double update(int now,bool aligned,int mode=0){
    const int j=int(momentum.size())-1;
    if(j<60)return 0;
    const int end=aligned?j:now;
    if(j>now||now>=int(commandIntegral.size()))throw std::logic_error("future sample");
    if(j!=used){
      double slope=0;
      for(int i=0;i<=60;++i)
        slope+=(i-30)*(momentum[j-60+i]-commandIntegral[end-60+i]);
      slope/=dt*18910.; // sum of squared centered indices from -30 to +30
      double alpha=1-std::exp(-dt*(used<0?1:j-used)/.060);
      estimate+=alpha*(cap(slope)-estimate);
      if(mode){
        double shortSlope=0;
        for(int i=0;i<=32;++i)
          shortSlope+=(i-16)*(momentum[j-32+i]-commandIntegral[end-32+i]);
        shortSlope/=dt*2992.;
        fast+=(1-std::exp(-dt*(used<0?1:j-used)/.020))*(cap(shortSlope)-fast);
      }
      used=j;
    }
    if(mode==0)return estimate;
    if(mode==1)return fast;
    const double age=mode==2?.060:(now-j)*dt;
    return cap(estimate+std::min(3.,(.210+age)/.110)*(fast-estimate));
  }
};
