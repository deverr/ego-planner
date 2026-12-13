#include <ros/callback_queue.h>
#include "so3_control_nodelet.cpp"
int main(int argc,char** argv) {
 ros::init(argc,argv,"so3_control");
 ros::NodeHandle nh;
 SO3ControlNodelet ctrl;
 ctrl.init(ros::this_node::getName(),ros::M_string{},ros::V_string{},ros::getGlobalCallbackQueue(),ros::getGlobalCallbackQueue());
 ros::spin();
}
