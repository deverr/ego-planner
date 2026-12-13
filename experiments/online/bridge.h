#pragma once
#include <Eigen/Dense>
#include <array>
using Vec=Eigen::Vector3d;
using Points=Eigen::Matrix<double,3,Eigen::Dynamic>;
struct Column { Vec center; double radius; };
using Gate=std::array<Column,2>;
constexpr double body=.33, knot=.25;
constexpr int knots=20, step_ms=4000, stages=3;
void startEgo(int argc,char** argv);
bool rebound(const Points& seed,const Gate& obstacles,Points& result,int sim_ms);

void stopEgo();
