// Simulation research only. State vectors are expressed in one world frame.
// Input samples are consumed in source-stamp order. No current truth or commands.
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

namespace odom_age {
using V = Eigen::Vector3d;
struct State { double t; V p, v; };
enum class Mode { Raw, CV, CA5, CA20, CA50, CA100, Single, Multi, KF1, KF10, KF100 };
inline Mode mode(const std::string& name) {
  for (const auto& entry : std::vector<std::pair<std::string,Mode>>{
         {"raw",Mode::Raw},{"cv",Mode::CV},{"ca5",Mode::CA5},
         {"ca20",Mode::CA20},{"ca50",Mode::CA50},{"ca100",Mode::CA100},
         {"kf1",Mode::KF1},{"kf10",Mode::KF10},{"kf100",Mode::KF100},
         {"single",Mode::Single},{"multi",Mode::Multi}})
    if (name == entry.first) return entry.second;
  throw std::invalid_argument("unknown odometry compensation mode: " + name);
}

class Predictor {
  // Predict mean acceleration over each future horizon. Columns are backward
  // velocity slopes over five distinct lengths. A single weight per column
  // shared over x,y,z makes the estimate equivariant to rotations.
  using X = Eigen::Matrix<double,3,5>;
  using G = Eigen::Matrix<double,5,5>;
  using W = Eigen::Matrix<double,5,1>;
  struct Frame { State s; X x; };
  struct Fit {
    G gram = G::Zero();
    W rhs = W::Zero();
    W weights = W::Zero();
  };
  const std::array<double,5> windows_{{.005,.020,.050,.100,.160}};
  const std::array<double,5> horizons_{{.010,.025,.050,.080,.120}};
  std::array<Fit,5> models_;
  std::deque<Frame> hist_;
  Mode mode_;
  Eigen::Matrix2d cov_=Eigen::Matrix2d::Identity();
  V kvel_=V::Zero(), kacc_=V::Zero();
  bool kalman() const {return mode_>=Mode::KF1;}

  // Velocity + acceleration KF with continuous white jerk, shared scalar
  // covariance on three axes. Current position is anchored to the odometry.
  void updateKF(const State& s) {
    const double r=.02*.02;
    if (!ready()) {
      kvel_=s.v;
      kacc_.setZero();
      cov_<<r,0,0,10;
      return;
    }
    const double dt=s.t-stamp();
    const double q=mode_==Mode::KF1 ? 1 : (mode_==Mode::KF10 ? 10 : 100);
    Eigen::Matrix2d F,Q;
    F<<1,dt,0,1;
    Q<<dt*dt*dt/3,dt*dt/2,dt*dt/2,dt;
    cov_=F*cov_*F.transpose()+q*Q;
    const Eigen::Vector2d gain=cov_.col(0)/(cov_(0,0)+r);
    kvel_+=dt*kacc_;
    V innovation=s.v-kvel_;
    kvel_+=gain(0)*innovation;
    kacc_+=gain(1)*innovation;
    cov_-=gain*cov_.row(0).eval();
  }

  const Frame* past(double t) const {
    if (hist_.empty() || t < hist_.front().s.t - 1e-6) return nullptr;
    auto it = std::lower_bound(hist_.begin(),hist_.end(),t,
      [](const Frame& f, double x){return f.s.t < x;});
    if (it == hist_.end()) return &hist_.back();
    if (it != hist_.begin() && t-(it-1)->s.t < it->s.t-t) --it;
    return &*it;
  }

  static V limit(const V& a) {
    const double n=a.norm();
    return n>15 ? V(a*(15/n)) : a;
  }

 public:
  explicit Predictor(Mode m=Mode::Raw) : mode_(m) {}
  void reset() { hist_.clear(); models_={}; }
  bool ready() const { return !hist_.empty(); }
  double stamp() const { return hist_.back().s.t; }
  bool observe(const State& s) {
    if (!std::isfinite(s.t) || !s.p.allFinite() || !s.v.allFinite()) return false;
    if (ready() && s.t<=stamp()) return false;
    if (ready() && s.t-stamp()>.2) reset();
    if(kalman()) updateKF(s);
    Frame current{s,X::Zero()};
    for (int k=0;k<5;++k) {
      const Frame* q=past(s.t-windows_[k]);
      if (q && s.t-q->s.t>1e-5)
        current.x.col(k)=(s.v-q->s.v)/(s.t-q->s.t);
    }
    // A prediction from q may be scored only after its target has arrived.
    // The regression operates in source time, independent of callback bursts.
    if (ready() && (mode_==Mode::Multi || mode_==Mode::Single)) {
      const double decay=std::exp(-(s.t-stamp())/2.0);
      for (int k=0;k<5;++k) {
        if (mode_==Mode::Single && k!=2) continue;
        const Frame* q=past(s.t-horizons_[k]);
        if (!q || std::abs((s.t-q->s.t)-horizons_[k])>.003) continue;
        const V y=(s.v-q->s.v)/(s.t-q->s.t);
        Fit& fit=models_[k];
        fit.gram=decay*fit.gram + q->x.transpose()*q->x;
        fit.rhs=decay*fit.rhs + q->x.transpose()*y;
        // Tikhonov prior of zero acceleration. Never invert a covariance.
        fit.weights=(fit.gram+25.0*G::Identity()).ldlt().solve(fit.rhs);
      }
    }
    hist_.push_back(current);
    while (hist_.size()>128 || s.t-hist_.front().s.t>.25) hist_.pop_front();
    return true;
  }

  State predict(double now) const {
    if (!ready()) throw std::logic_error("missing odometry");
    const Frame& f=hist_.back();
    State out=f.s;
    const double h=now-f.s.t;
    // Outside the experiment envelope do not extrapolate or retimestamp.
    if (!(h>0 && h<=.1200001) || mode_==Mode::Raw) return out;
    out.t=now;
    if (kalman()) {
      const V a=limit(kacc_);
      out.v=kvel_+h*a;
      out.p+=h*kvel_+.5*h*h*a;
      return out;
    }
    out.p+=h*f.s.v;
    if (mode_==Mode::CV) return out;
    if (mode_!=Mode::Multi) {
      V a;
      if (mode_==Mode::Single) a=f.x*models_[2].weights;
      else a=f.x.col(int(mode_)-int(Mode::CA5));
      a=limit(a);
      out.v+=h*a;
      out.p+=.5*h*h*a;
      return out;
    }
    // Integrate the piecewise-linear predicted velocity increment. The
    // query time is the actual controller invocation, not relay arrival.
    V last=V::Zero();
    double left=0;
    for (int k=0;k<5;++k) {
      const double right=horizons_[k];
      const V end=right*limit(f.x*models_[k].weights);
      const double span=std::min(h,right)-left;
      const V dv=last+(end-last)*(span/(right-left));
      out.p+=.5*span*(last+dv);
      if (h<=right || k==4) { out.v+=dv; break; }
      last=end;
      left=right;
    }
    return out;
  }
};
} // namespace odom_age
