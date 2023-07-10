#ifndef WOLF_NAVIGATION_GPS_MAP_CONVERTER_H
#define WOLF_NAVIGATION_GPS_MAP_CONVERTER_H

#include <ros/ros.h>
#include <ros/console.h>
#include <geometry_msgs/Pose.h>
#include <tf2_ros/transform_listener.h>

#include <cstdio>

namespace wolf_navigation_utils {

#define MAP_FRAME "map"
#define UTM_FRAME "utm"

/**
 * @brief GpsMapConverter
 */
class GpsMapConverter
{

public:

  typedef std::shared_ptr<GpsMapConverter> Ptr;

  GpsMapConverter(ros::NodeHandle& nh);

  bool init(const std::string& tf_prefix = "", const std::string& gps_topic = "gps/fix",
            const std::string& map_frame = MAP_FRAME, const std::string& utm_frame = UTM_FRAME);

  void mapToGps(const geometry_msgs::Pose& map_T_waypoint, double& latitude, double& longitude, double& yaw);

  void gpsToMap(const double& latitude, const double& longitude, const double& yaw, geometry_msgs::Pose& map_T_waypoint);

  bool isGpsEnabled();

private:

  ros::NodeHandle nh_;

  bool gps_enabled_;

  std::string tf_prefix_;
  std::string map_frame_;
  std::string utm_frame_;
  std::string utm_zone_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};

} // namespace

#endif
