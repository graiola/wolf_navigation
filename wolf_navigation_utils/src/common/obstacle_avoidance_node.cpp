#include "wolf_navigation_utils/common/obstacle_avoidance.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "obstacle_avoidance_node");

    ros::NodeHandle nh("obstacle_avoidance");

    ObstacleAvoidance obstacle_avoidance;
    if(!obstacle_avoidance.init(nh))
      return 1;

    ros::spin();

    return 0;
}
