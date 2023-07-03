#include "task_waypoints/task_waypoints.h"
#include <task_interface/task_manager.h>

#include <yaml-cpp/yaml.h>
#include <robot_localization/navsat_conversions.h>
#include <sensor_msgs/NavSatFix.h>

using namespace task_interface;

namespace task_waypoints
{

#define MAP_FRAME "map"
#define UTM_FRAME "utm"

TaskWaypoints::TaskWaypoints()
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>();
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
}

void TaskWaypoints::init(const ros::NodeHandle& nh, unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{

  Task::init(nh,priority,task_manager,task_name);

  nh_.param("patrol_mode", patrol_mode_, false);
  std::string waypoints_topic = "waypoints";
  nh_.getParam("waypoints_topic", waypoints_topic);
  waypoints_file_ = "/tmp/waypoints.yaml";
  nh_.getParam("waypoints_file", waypoints_file_);
  std::string gps_topic = "gps/fix";
  nh_.getParam("gps_topic", gps_topic);
  robot_base_frame_ = "base_link";
  nh_.getParam("robot_base_frame", robot_base_frame_);
  std::string tf_prefix = "";
  nh_.getParam("tf_prefix", tf_prefix);

  // Check and fix tf_prefix
  if(tf_prefix == "/")
    tf_prefix = "";
  else if (!tf_prefix.empty())
    tf_prefix = tf_prefix + "/";

  tf_prefix_ = tf_prefix;

  #ifdef RT_GUI
  if(spawn_interface_)
  {
    rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Patrol mode"),&patrol_mode_);
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Add waypoint"),boost::bind(&TaskWaypoints::addWaypoint ,this));
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Save waypoints"),boost::bind(&TaskWaypoints::saveWaypoints ,this));
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Load waypoints"),boost::bind(&TaskWaypoints::loadWaypoints ,this));
  }
  #endif

  // Get the utm zone if we are performing outdoor navigation
  auto gps_msg = ros::topic::waitForMessage<sensor_msgs::NavSatFix>(gps_topic,nh_,ros::Duration(3.0));
  if(gps_msg != nullptr)
  {
    // Get the UTM zone from the GPS signal
    double utm_y, utm_x;
    RobotLocalization::NavsatConversions::LLtoUTM(gps_msg->latitude, gps_msg->longitude, utm_y, utm_x, utm_zone_);
    gps_enabled_ = true;
  }
  else
  {
    ROS_WARN("Can not retrieve utm zone from the GPS topic, be sure that %s is being published, proceeding without it...",gps_topic.c_str());
    gps_enabled_ = false;
  }

  waypoints_.reset(new Waypoints(waypoints_topic));

  // Add ROS services
  add_waypoint_  = nh_.advertiseService("add_waypoint",  &TaskWaypoints::addWaypointCB, this);
  add_waypoints_ = nh_.advertiseService("add_waypoints", &TaskWaypoints::addWaypointsCB, this);
}

bool TaskWaypoints::addWaypointsCB(task_waypoints::AddWaypointsRequest& req, task_waypoints::AddWaypointsResponse& res)
{
  const auto wps = req.waypoints;
  for(unsigned int i=0; i<wps.size(); i++)
  {
    const auto  wp = wps[i];
    addWaypoint(wp.x,wp.y,wp.yaw,wp.global_coord,wp.hold);
  }
  res.success = true;
  return res.success;
}

bool TaskWaypoints::addWaypointCB(task_waypoints::AddWaypointRequest& req, task_waypoints::AddWaypointResponse& res)
{
  const auto wp = req.waypoint;
  addWaypoint(wp.x,wp.y,wp.yaw,wp.global_coord,wp.hold);
  res.success = true;
  return res.success;
}

TaskWaypoints::~TaskWaypoints()
{
  waypoints_->removeAllWaypoints();
}

void TaskWaypoints::onIdle()
{
}

void TaskWaypoints::onPaused()
{
}

void TaskWaypoints::onRunning()
{
  if(waypoints_->getNumberOfWaypoints())
  {
    auto id = waypoints_->getCurrentWaypointId();
    if(id != -1)
    {

      goal_ = waypoints_->getCurrentWaypointGoal();
      pause_time_ = waypoints_->getCurrentWaypointPauseTime();

      if (task_manager_->isGoalReached())
      {
        if(patrol_mode_)
          waypoints_->moveToNextWaypoint();
        else
          waypoints_->removeWaypoint(id);
        ROS_INFO("Reached waypoint %i",id);
      }
      else if (task_manager_->isGoalAborted())
      {
        ROS_WARN("Can not reach waypoint %i, aborted",id);
        setTrigger(Task::PAUSED);
      }
    }
  }
  else {
    setTrigger(Task::FINISHED);
  }
}

void TaskWaypoints::onFinished()
{
}

void TaskWaypoints::entryIdle()
{
  ROS_INFO("Reset all waypoints");
  waypoints_->removeAllWaypoints();
}

void TaskWaypoints::entryPaused()
{
  ROS_INFO("Stop tracking the current waypoint");
}

void TaskWaypoints::entryRunning()
{
  ROS_INFO("Start tracking waypoints");
}

void TaskWaypoints::entryFinished()
{
  ROS_INFO("Finished tracking waypoints");
}

void TaskWaypoints::mapToGps(const geometry_msgs::Pose& map_T_waypoint, double& latitude, double& longitude, double& yaw)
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

void TaskWaypoints::gpsToMap(const double& latitude, const double& longitude, const double& yaw, geometry_msgs::Pose& map_T_waypoint)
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

void TaskWaypoints::addWaypoint()
{
  // Retrive current robot position
  geometry_msgs::Pose utm_T_waypoint;
  geometry_msgs::TransformStamped map_T_robot;

  try
  {
    map_T_robot = tf_buffer_->lookupTransform(tf_prefix_+MAP_FRAME, tf_prefix_+robot_base_frame_, ros::Time(0), ros::Duration(2.0));
  }
  catch (tf2::TransformException &ex)
  {
    ROS_ERROR("%s",ex.what());
    return;
  }

  waypoints_->addWaypoint(map_T_robot);
}

void TaskWaypoints::addWaypoint(const double& x, const double& y, const double& yaw, const bool& global, const double& pause_time)
{
  geometry_msgs::PoseStamped map_T_waypoint;
  map_T_waypoint.header.frame_id = tf_prefix_ + MAP_FRAME;

  if(global && gps_enabled_)
    gpsToMap(x,y,yaw,map_T_waypoint.pose);
  else
  {
    map_T_waypoint.pose.position.x = x;
    map_T_waypoint.pose.position.y = y;
    map_T_waypoint.pose.position.z = 0.0;
    yawToPose(yaw,map_T_waypoint.pose);
  }
  waypoints_->addWaypoint(map_T_waypoint,pause_time);
}

void TaskWaypoints::saveWaypoints()
{

  YAML::Emitter config;

  auto waypoints_list = waypoints_->getWaypointsList();
  std::vector<double> map_coordinates(3,0.0);
  std::vector<double> gps_coordinates(3,0.0);
  double pause_time = 0.0;
  geometry_msgs::Pose map_T_waypoint;

  config << YAML::BeginMap;
  config << YAML::Key << "waypoints" << YAML::Value;
  config << YAML::BeginSeq;
  for(unsigned int i = 0; i < waypoints_list.size(); i++)
  {
      map_T_waypoint  = waypoints_list[i]->getGoal().target_pose.pose;
      map_coordinates[0] = map_T_waypoint.position.x;
      map_coordinates[1] = map_T_waypoint.position.y;
      map_coordinates[2] = getPoseYaw(map_T_waypoint);
      pause_time = waypoints_list[i]->getPauseTime();

      if(gps_enabled_)
      {
        unsigned int n = 5; // Perform an average over n cycles
        double latitude_sum = 0.0;
        double longitude_sum = 0.0;
        double yaw_sum = 0.0;
        double latitude = 0.0;
        double longitude = 0.0;
        double yaw = 0.0;

        for(unsigned int i = 0; i<n; i++)
        {
          mapToGps(map_T_waypoint,latitude,longitude,yaw);
          latitude_sum += latitude;
          longitude_sum += longitude;
          yaw_sum += yaw;
        }
        gps_coordinates[0] = latitude_sum/n;
        gps_coordinates[1] = longitude_sum/n;
        gps_coordinates[2] = yaw_sum/n;
      }

      config << YAML::BeginMap;
      config << YAML::Key << "id" << YAML::Value << waypoints_list[i]->getId();
      config << YAML::Key << "map_coords" << YAML::Flow << map_coordinates;
      config << YAML::Key << "gps_coords" << YAML::Flow << gps_coordinates;
      config << YAML::Key << "pause_time" << YAML::Flow << pause_time;
      config << YAML::EndMap;
  }
  config << YAML::EndSeq;
  config << YAML::EndMap;

  std::ofstream fout(waypoints_file_);
  fout << config.c_str();

  ROS_INFO("Waypoints saved to %s",waypoints_file_.c_str());
}

void TaskWaypoints::loadWaypoints()
{

  ROS_INFO("Load waypoints from %s",waypoints_file_.c_str());

  move_base_msgs::MoveBaseGoal goal;
  geometry_msgs::Pose map_T_waypoint;

  waypoints_->removeAllWaypoints();

  YAML::Node config = YAML::LoadFile(waypoints_file_);
  const YAML::Node& waypoints = config["waypoints"];
  for (YAML::const_iterator it = waypoints.begin(); it != waypoints.end(); ++it)
  {
      const YAML::Node& waypoint = *it;
      unsigned int id                     = waypoint["id"].as<unsigned int>();
      std::vector<double> map_coordinates = waypoint["map_coords"].as<std::vector<double>>();
      std::vector<double> gps_coordinates = waypoint["gps_coords"].as<std::vector<double>>();
      double pause_time                   = waypoint["pause_time"].as<double>();

      // checks
      if(map_coordinates.size()!=3)
      {
        ROS_ERROR("Wrong map_coords dimensions");
        return;
      }

      if(gps_coordinates.size()!=3)
      {
        ROS_ERROR("Wrong gps_coords dimensions");
        return;
      }

      if(gps_enabled_)
      {
        unsigned int n = 5; // Perform an average over n cycles
        double x_sum = 0.0;
        double y_sum = 0.0;
        double yaw_sum = 0.0;
        for(unsigned int i = 0; i<n; i++)
        {
          gpsToMap(gps_coordinates[0],gps_coordinates[1],gps_coordinates[2],map_T_waypoint);
          x_sum += map_T_waypoint.position.x;
          y_sum += map_T_waypoint.position.y;
          yaw_sum += getPoseYaw(map_T_waypoint);
        }
        map_T_waypoint.position.x = x_sum/n;
        map_T_waypoint.position.y = y_sum/n;
        map_T_waypoint.position.z = 0;
        yawToPose(yaw_sum/n,map_T_waypoint);
      }
      else
      {
        map_T_waypoint.position.x = map_coordinates[0];
        map_T_waypoint.position.y = map_coordinates[1];
        map_T_waypoint.position.z = 0;
        yawToPose(map_coordinates[2],map_T_waypoint);
      }

      goal.target_pose.header.frame_id = tf_prefix_+MAP_FRAME;
      goal.target_pose.pose.position = map_T_waypoint.position;
      goal.target_pose.pose.orientation = map_T_waypoint.orientation;

      waypoints_->addWaypoint(goal,id,pause_time);
  }
}


}  // namespace
