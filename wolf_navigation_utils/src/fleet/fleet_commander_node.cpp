#include <ros/ros.h>

#include <wolf_navigation_utils/fleet/fleet_commander.h>

int main(int argc, char *argv[])
{
  // Start node
  ros::init(argc, argv, "fleet_commander_node");
  ros::NodeHandle nh("fleet_commander");

  wolf_navigation_utils::FleetCommander commander;
  commander.init(nh);

  ros::spin();
}
