#include "wolf_navigation_utils/common/gps_map_converter.h"
#include "wolf_navigation_utils/common/common.h"
#include <tf/transform_datatypes.h>

GpsMapConverter::GpsMapConverter()
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>();
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
}

void GpsMapConverter::init()
{
  auto gps_msg = ros::topic::waitForMessage<sensor_msgs::NavSatFix>(gps_topic,nh_,ros::Duration(3.0));
  // Get the UTM zone from the GPS signal
  double utm_y, utm_x;
  RobotLocalization::NavsatConversions::LLtoUTM(gps_msg->latitude, gps_msg->longitude, utm_y, utm_x, utm_zone_);
}

void GpsMapConverter::mapToGps(const geometry_msgs::Pose& map_T_waypoint, double& latitude, double& longitude, double& yaw)
{
  geometry_msgs::Pose utm_T_waypoint;
  geometry_msgs::TransformStamped utm_T_map;

  try
  {
    utm_T_map = tf_buffer_->lookupTransform(tf_prefix_+UTM_FRAME, tf_prefix_+MAP_FRAME, ros::Time(0), ros::Duration(5.0));
  }
  catch (tf2::TransformException &ex)
  {
    ROS_ERROR("%s",ex.what());
    return;
  }

  tf2::doTransform(map_T_waypoint,utm_T_waypoint,utm_T_map);

  RobotLocalization::NavsatConversions::UTMtoLL(utm_T_waypoint.position.y,
                                                utm_T_waypoint.position.x,
                                                utm_zone_,
                                                latitude,
                                                longitude);

  yaw = getPoseYaw(map_T_waypoint);
}

void GpsMapConverter::gpsToMap(const double& latitude, const double& longitude, const double& yaw, geometry_msgs::Pose& map_T_waypoint)
{
  geometry_msgs::Pose utm_T_waypoint;
  geometry_msgs::TransformStamped map_T_utm;

  try
  {
    map_T_utm = tf_buffer_->lookupTransform(tf_prefix_+MAP_FRAME, tf_prefix_+UTM_FRAME, ros::Time(0), ros::Duration(5.0));
  }
  catch (tf2::TransformException &ex)
  {
    ROS_ERROR("%s",ex.what());
    return;
  }

  double utm_x, utm_y;
  RobotLocalization::NavsatConversions::LLtoUTM(latitude,
                                                longitude,
                                                utm_y,
                                                utm_x,
                                                utm_zone_);

  utm_T_waypoint.position.x = utm_x;
  utm_T_waypoint.position.y = utm_y;
  utm_T_waypoint.position.z = 0.0;
  yawToPose(yaw,utm_T_waypoint);

  tf2::doTransform(utm_T_waypoint,map_T_waypoint,map_T_utm);
}
