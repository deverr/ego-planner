// Only this translation unit needs ROS/PCL headers.
#include "bridge.h"
#include "bspline_opt/bspline_optimizer.h"
#include <ros/ros.h>

namespace {
constexpr double dx=.05;
GridMap::Ptr grid;
ego_planner::BsplineOptimizer opt;
}
void startEgo(int argc,char** argv){
  ros::init(argc,argv,"clearance_bench",ros::init_options::NoRosout);
  static ros::NodeHandle nh("~");
  nh.setParam("grid_map/resolution",dx);
  nh.setParam("grid_map/map_size_x",24.);
  nh.setParam("grid_map/map_size_y",12.);
  nh.setParam("grid_map/map_size_z",2.);
  nh.setParam("grid_map/ground_height",1.);
  nh.setParam("optimization/lambda_smooth",1.);
  nh.setParam("optimization/lambda_collision",.5);
  nh.setParam("optimization/lambda_feasibility",.1);
  nh.setParam("optimization/lambda_fitness",1.);
  nh.setParam("optimization/dist0",.5);
  nh.setParam("optimization/max_vel",4.);
  nh.setParam("optimization/max_acc",2.8);
  grid.reset(new GridMap);
  grid->initMap(nh);
  opt.setParam(nh);
  opt.setEnvironment(grid);
  opt.a_star_.reset(new AStar);
  opt.a_star_->initGridMap(grid,Eigen::Vector3i(60,60,14));
}
bool rebound(const Points& seed,const Gate& obstacles,Points& result,int sim_ms){
  // Local frame centered on the gate. No callbacks or future gates.
  (void)sim_ms; // Leave the native A* wall-time timeout active.
  grid->resetBuffer(Vec(-1.1,-4.,1.),Vec(1.1,4.,3.));
  for(const auto& col:obstacles){
    const double r=col.radius+body;
    for(int i=-20;i<20;++i) for(int j=-80;j<80;++j){
      double x=(i+.5)*dx,y=(j+.5)*dx;
      if(std::hypot(x-col.center.x(),y-col.center.y())<=r)
        for(int k=0;k<40;++k)grid->setOccupied(Vec(x,y,1.+(k+.5)*dx));
    }
  }
  Eigen::MatrixXd q=seed;
  opt.initControlPoints(q,true);
  bool ok=opt.BsplineOptimizeTrajRebound(q,knot);
  if(!ok||!q.allFinite())return false;
  result=q;
  return true;
}

void stopEgo(){
  opt.a_star_.reset();
  opt.setEnvironment(GridMap::Ptr());
  grid.reset();
  ros::shutdown();
}
