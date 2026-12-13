#pragma once
// Uniform cubic B-spline. The squared jerk integral is proportional to
// ||D^3 q||^2. Fix CPs 0:2 and 16:18 for zero lateral p,v,a at both ends.
// At t=2 the evaluation row on control points 8,9,10 is (1,4,1)/6.
inline Eigen::VectorXd smoothBasis(){
  Eigen::MatrixXd D=Eigen::MatrixXd::Zero(16,19);
  for(int i=0;i<16;++i)D.row(i).segment(i,4)<<-1.,3.,-3.,1.;
  auto A=D.middleCols(3,13);
  Eigen::VectorXd h=Eigen::VectorXd::Zero(13);
  h.segment(5,3)<<1./6,4./6,1./6;
  Eigen::VectorXd q=(A.transpose()*A).ldlt().solve(h);
  return q/h.dot(q);
}
inline Points centeredSpline(const Points& seed,const Gate& g){
  static const Eigen::VectorXd shape=smoothBasis();
  const double y=g[0].center.y()-direction(g)*(body+g[0].radius+width(g)*.5);
  Points q=seed;
  q.row(1).segment(3,13)=y*shape.transpose();
  if(!valid(q,g)||std::abs(Cubic{q}.at(2).y()-y)>1e-10)
    throw std::logic_error("infeasible center spline");
  return q;
}
