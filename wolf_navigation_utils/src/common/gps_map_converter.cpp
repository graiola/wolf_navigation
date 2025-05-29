#include "wolf_navigation_utils/common/gps_map_converter.h"
#include "wolf_navigation_utils/common/common.h"
#include <robot_localization/navsat_conversions.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf/transform_datatypes.h>

using namespace wolf_navigation_utils;

GpsMapConverter::GpsMapConverter(ros::NodeHandle& nh)
  :nh_(nh), gps_enabled_(false)
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>();
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
}

bool GpsMapConverter::init(const std::string& tf_prefix, const std::string& gps_topic, const std::string& map_frame, const std::string& utm_frame)
{

  gps_enabled_ = true;

  tf_prefix_ = tf_prefix;
  map_frame_ = map_frame;
  utm_frame_ = utm_frame;

  auto gps_msg = ros::topic::waitForMessage<sensor_msgs::NavSatFix>(gps_topic,nh_,ros::Duration(3.0));
  if(gps_msg != nullptr)
  {
    // Get the UTM zone from the GPS signal
    double utm_y, utm_x;
    RobotLocalization::NavsatConversions::LLtoUTM(gps_msg->latitude, gps_msg->longitude, utm_y, utm_x, utm_zone_);

    // Check if the UTM frame is available
    try
    {
      tf_buffer_->lookupTransform(tf_prefix_+utm_frame_, tf_prefix_+map_frame_, ros::Time(0), ros::Duration(5.0));
    }
    catch (...)
    {
      gps_enabled_ = false;
    }
  }
  else
  {
    gps_enabled_ = false;
  }

  if(!gps_enabled_)
    ROS_WARN("[GpsMapConverter] Can not retrieve utm zone from the GPS topic, be sure that %s is being published and utm frame is available, proceeding without it...",gps_topic.c_str());

  return gps_enabled_;
}

bool GpsMapConverter::mapToGps(const geometry_msgs::Pose& map_T_pose, double& latitude, double& longitude, double& yaw)
{
  geometry_msgs::Pose utm_T_pose;
  geometry_msgs::TransformStamped utm_T_map;

  try
  {
    utm_T_map = tf_buffer_->lookupTransform(tf_prefix_+utm_frame_, tf_prefix_+map_frame_, ros::Time(0), ros::Duration(5.0));
  }
  catch (tf2::TransformException &ex)
  {
    ROS_ERROR("[GpsMapConverter] %s",ex.what());
    return false;
  }

  tf2::doTransform(map_T_pose,utm_T_pose,utm_T_map);

  RobotLocalization::NavsatConversions::UTMtoLL(utm_T_pose.position.y,
                                                utm_T_pose.position.x,
                                                utm_zone_,
                                                latitude,
                                                longitude);

  yaw = getPoseYaw(map_T_pose);

  return true;
}

bool GpsMapConverter::gpsToMap(const double& latitude, const double& longitude, const double& yaw, geometry_msgs::Pose& map_T_pose)
{
  geometry_msgs::Pose utm_T_pose;
  geometry_msgs::TransformStamped map_T_utm;

  try
  {
    map_T_utm = tf_buffer_->lookupTransform(tf_prefix_+map_frame_, tf_prefix_+utm_frame_, ros::Time(0), ros::Duration(5.0));
  }
  catch (tf2::TransformException &ex)
  {
    ROS_ERROR("[GpsMapConverter] %s",ex.what());
    return false;
  }

  double utm_x, utm_y;
  RobotLocalization::NavsatConversions::LLtoUTM(latitude,
                                                longitude,
                                                utm_y,
                                                utm_x,
                                                utm_zone_);

  utm_T_pose.position.x = utm_x;
  utm_T_pose.position.y = utm_y;
  utm_T_pose.position.z = 0.0;
  yawToPose(yaw,utm_T_pose);

  tf2::doTransform(utm_T_pose,map_T_pose,map_T_utm);

  return true;
}

bool GpsMapConverter::isGpsEnabled()
{
  return gps_enabled_;
}
