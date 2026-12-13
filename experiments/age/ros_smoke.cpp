// Link this standalone test to SO3Control.cpp and a ROS 1 installation.
// Compile with the so3_control/src directory on the include path.
#include <ros/callback_queue.h>
#include "so3_control_nodelet.cpp"
#include <iostream>
static double age=-1, force=0;
void gotAge(const std_msgs::Float64::ConstPtr& msg) {age=msg->data;}
void gotForce(const quadrotor_msgs::SO3Command::ConstPtr& msg) { force=msg->force.x; }
int main(int argc,char** argv) {
  ros::init(argc,argv,"age_test");
  ros::NodeHandle nh("/age_test");
  const bool lp=argc>1;
  nh.setParam("age_compensation",lp ? std::string(argv[1])+"+lp" : std::string("multi"));
  SO3ControlNodelet ctrl;
  ctrl.init("/age_test",ros::M_string{},ros::V_string{},ros::getGlobalCallbackQueue(),ros::getGlobalCallbackQueue());
  auto pub=nh.advertise<nav_msgs::Odometry>("odom",10);
  auto pc=nh.advertise<quadrotor_msgs::PositionCommand>("position_cmd",10);
  auto sub=nh.subscribe("input_age_ms",10,gotAge);
  auto sc=nh.subscribe("so3_cmd",10,gotForce);
  for (int i=0;i<100;++i) {
    ros::spinOnce();
    if(pub.getNumSubscribers() && pc.getNumSubscribers() && sub.getNumPublishers() && sc.getNumPublishers()) break;
    ros::WallDuration(.01).sleep();
  }
  nav_msgs::Odometry odom;
  odom.pose.pose.orientation.w=1;
  odom.twist.twist.linear.x=1;
  quadrotor_msgs::PositionCommand cmd;
  cmd.velocity.x=1;
  // At x=0 in the delayed sample, constant velocity 1 m/s, command x=0.
  // An unchanged measurement gives zero x force. Prediction gives -kx*age.
  for(int i=0;i<25;++i) {
    odom.header.stamp=ros::Time::now()-ros::Duration(.05);
    pub.publish(odom);
    ros::spinOnce();
    pc.publish(cmd);
    ros::spinOnce();
    ros::WallDuration(.005).sleep();
    ros::spinOnce();
  }
  std::cout<<"ROS input age ms "<<age<<", force x "<<force<<std::endl;
  if(lp) return age>=49.9 && age<120 && std::isfinite(force) && force<0 ? 0 : 1;
  return (age>=49.9 && age<120 && std::abs(force+5.7*age/1000.)<.002) ? 0 : 1;
}
