#ifndef WOLF_NAVIGATION_GPS_MAP_CONVERTER_H
#define WOLF_NAVIGATION_GPS_MAP_CONVERTER_H

#include <ros/ros.h>
#include <ros/console.h>
#include <geometry_msgs/Pose.h>

#include <cstdio>

namespace wolf_navigation_utils {

/**
 * @brief GpsMapConverter
 */
class GpsMapConverter
{

public:

  GpsMapConverter();

  void init();

  void mapToGps(const geometry_msgs::Pose& map_T_waypoint, double& latitude, double& longitude, double& yaw);

  void gpsToMap(const double& latitude, const double& longitude, const double& yaw, geometry_msgs::Pose& map_T_waypoint);

};

} // namespace

#endif
