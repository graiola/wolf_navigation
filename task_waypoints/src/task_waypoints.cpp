#include "task_waypoints/task_waypoints.h"
#include <task_interface/task_manager.h>

#include <yaml-cpp/yaml.h>
#include <robot_localization/navsat_conversions.h>
#include <sensor_msgs/NavSatFix.h>

#include <wolf_controller_utils/tools.h>

#include <wolf_navigation_utils/common/map_saver.h>

using namespace task_interface;
using namespace wolf_navigation_utils;
using namespace wolf_controller_utils;

namespace task_waypoints
{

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
  maps_path_ = "/tmp";
  nh_.getParam("maps_path", maps_path_);

  #ifdef RT_GUI
  if(spawn_interface_)
  {
    rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Patrol mode"),patrol_mode_,boost::bind(&TaskWaypoints::setPatrolMode, this, _1));
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Add waypoint"),boost::bind(&TaskWaypoints::addWaypoint ,this));
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Save waypoints"),boost::bind(&TaskWaypoints::saveWaypoints ,this));
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Load waypoints"),boost::bind(&TaskWaypoints::loadWaypoints ,this));
  }
  #endif

  waypoints_= std::make_shared<Waypoints>(waypoints_topic,maps_path_,tf_prefix_+"waypoint");

  gps_map_converter_ = std::make_shared<GpsMapConverter>(nh_);
  gps_map_converter_->init(tf_prefix_,gps_topic,MAP_FRAME,UTM_FRAME);

  // Add ROS services
  add_waypoint_  = nh_.advertiseService("add_waypoint",  &TaskWaypoints::addWaypointCB, this);
  add_waypoints_ = nh_.advertiseService("add_waypoints", &TaskWaypoints::addWaypointsCB, this);
  append_waypoint_  = nh_.advertiseService("append_waypoint",  &TaskWaypoints::appendWaypointCB, this);
  append_waypoints_ = nh_.advertiseService("append_waypoints", &TaskWaypoints::appendWaypointsCB, this);
  set_patrol_mode_srv_ = nh_.advertiseService(
    "set_patrol_mode",
    &TaskWaypoints::setPatrolModeCB,
    this);
}

bool TaskWaypoints::addWaypointsCB(wolf_msgs::AddWaypointsRequest& req, wolf_msgs::AddWaypointsResponse& res)
{
  if(req.waypoints.empty())
  {
    ROS_WARN("[TaskWaypoints] add_waypoints rejected: empty request");
    res.success = false;
    return true;
  }

  const auto wps = req.waypoints;
  for(unsigned int i=0; i<wps.size(); i++)
  {
    const auto wp = wps[i];
    const int id = wp.header.seq > 0 ? static_cast<int>(wp.header.seq) : -1;
    addWaypoint(wp.x, wp.y, wp.z, wp.yaw, wp.use_yaw, wp.global_coord, wp.hold, id);
  }
  ROS_INFO("[TaskWaypoints] add_waypoints processed %zu waypoint(s) with legacy add-or-update semantics", req.waypoints.size());
  res.success = true;
  return true;
}

bool TaskWaypoints::appendWaypointsCB(wolf_msgs::AddWaypointsRequest& req, wolf_msgs::AddWaypointsResponse& res)
{
  if(req.waypoints.empty())
  {
    ROS_WARN("[TaskWaypoints] append_waypoints rejected: empty request");
    res.success = false;
    return true;
  }

  const auto wps = req.waypoints;
  for(unsigned int i=0; i<wps.size(); i++)
  {
    const auto wp = wps[i];
    addWaypoint(wp.x, wp.y, wp.z, wp.yaw, wp.use_yaw, wp.global_coord, wp.hold, -1);
  }
  ROS_INFO("[TaskWaypoints] append_waypoints appended %zu new waypoint(s)", req.waypoints.size());
  res.success = true;
  return true;
}

void TaskWaypoints::setPatrolMode(bool patrol)
{
  patrol_mode_ = patrol;
  if(waypoints_)
  {
    waypoints_->setConnectEnds(patrol_mode_);
    waypoints_->updateConnections();
  }
}

bool TaskWaypoints::setPatrolModeCB(
  std_srvs::SetBoolRequest& req,
  std_srvs::SetBoolResponse& res)
{
  setPatrolMode(req.data);
  res.success = true;
  res.message = patrol_mode_ ? "patrol mode enabled" : "patrol mode disabled";
  return true;
}

bool TaskWaypoints::addWaypointCB(wolf_msgs::AddWaypointRequest& req, wolf_msgs::AddWaypointResponse& res)
{
  const auto wp = req.waypoint;
  const int id = wp.header.seq > 0 ? static_cast<int>(wp.header.seq) : -1;
  addWaypoint(wp.x, wp.y, wp.z, wp.yaw, wp.use_yaw, wp.global_coord, wp.hold, id);
  ROS_INFO("[TaskWaypoints] add_waypoint processed with legacy add-or-update semantics, requested id=%d", id);
  res.success = true;
  return true;
}

bool TaskWaypoints::appendWaypointCB(wolf_msgs::AddWaypointRequest& req, wolf_msgs::AddWaypointResponse& res)
{
  const auto wp = req.waypoint;
  addWaypoint(wp.x, wp.y, wp.z, wp.yaw, wp.use_yaw, wp.global_coord, wp.hold, -1);
  ROS_INFO("[TaskWaypoints] append_waypoint appended a new waypoint");
  res.success = true;
  return true;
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
        // Save the map if requested
        if(waypoints_->getCurrentWaypointMapSaveOption())
          saveExploredMap("map_wp_"+std::to_string(id));
        // Load the map if requested
        if(waypoints_->getCurrentWaypointMapLoadOption())
          loadExploredMap(waypoints_->getCurrentWaypointMapToLoad());
        if(patrol_mode_)
          waypoints_->moveToNextWaypoint();
        else
          waypoints_->removeWaypoint(id);
        ROS_INFO("[TaskWaypoints] Reached waypoint %i",id);
      }
      else if (task_manager_->isGoalAborted())
      {
        ROS_WARN("[TaskWaypoints] Can not reach waypoint %i, aborted",id);
        setTrigger(Task::PAUSED);
      }
    }
  }
  else
    setTrigger(Task::FINISHED);
}

void TaskWaypoints::onFinished()
{
}

void TaskWaypoints::entryIdle()
{
  ROS_INFO("[TaskWaypoints] Idle. Keeping prepared waypoint list until reset_task/clear is requested");
}

void TaskWaypoints::entryPaused()
{
  ROS_INFO("[TaskWaypoints] Stop tracking the current waypoint");
}

void TaskWaypoints::entryRunning()
{
  ROS_INFO("[TaskWaypoints] Start tracking waypoints");
}

void TaskWaypoints::entryFinished()
{
  ROS_INFO("[TaskWaypoints] Finished tracking waypoints");
}

bool TaskWaypoints::canStart(std::string& reason) const
{
  if (!waypoints_ || waypoints_->getNumberOfWaypoints() == 0)
  {
    reason = "No waypoints available";
    return false;
  }
  return true;
}

void TaskWaypoints::onStartCommand()
{
  if(waypoints_ && waypoints_->getNumberOfWaypoints())
  {
    goal_ = waypoints_->getCurrentWaypointGoal();
    pause_time_ = waypoints_->getCurrentWaypointPauseTime();
  }
}

void TaskWaypoints::onResetCommand()
{
  if(waypoints_)
  {
    ROS_INFO("[TaskWaypoints] Reset all waypoints");
    waypoints_->removeAllWaypoints();
  }
}

void TaskWaypoints::addWaypoint()
{
  // Retrive current robot position
  geometry_msgs::Pose utm_T_waypoint;
  geometry_msgs::TransformStamped map_T_robot = getRobotPose();
  waypoints_->addWaypoint(map_T_robot);
}

void TaskWaypoints::addWaypoint(const double& x, const double& y, const double& z,  const double& yaw, const bool& use_yaw, const bool& global, const double& pause_time, const int& id)
{
  geometry_msgs::PoseStamped map_T_waypoint;
  map_T_waypoint.header.frame_id = tf_prefix_ + MAP_FRAME;

  if(global && gps_map_converter_->isGpsEnabled())
    gps_map_converter_->gpsToMap(x,y,yaw,map_T_waypoint.pose);
  else
  {
    map_T_waypoint.pose.position.x = x;
    map_T_waypoint.pose.position.y = y;
    map_T_waypoint.pose.position.z = z;
    if(use_yaw) // Use yaw value in the msg
      yawToPose(yaw,map_T_waypoint.pose);
    else
    {
      if(!waypoints_->getWaypointsList().empty() && waypoints_->getWaypointsList().back()->getId() != id)
      {
        auto prev_wp = waypoints_->getWaypointsList().back();
        double current_wp_x = prev_wp->getGoal().target_pose.pose.position.x;
        double current_wp_y = prev_wp->getGoal().target_pose.pose.position.y;
        yawToPose(std::atan2(y-current_wp_y,x-current_wp_x),map_T_waypoint.pose);
      }
      else if(waypoints_->getWaypointsList().size()>1 && waypoints_->getWaypointsList().back()->getId() == id)
      {
        auto prev_wp = waypoints_->getWaypointsList().at(waypoints_->getWaypointsList().size()-2);
        double current_wp_x = prev_wp->getGoal().target_pose.pose.position.x;
        double current_wp_y = prev_wp->getGoal().target_pose.pose.position.y;
        yawToPose(std::atan2(y-current_wp_y,x-current_wp_x),map_T_waypoint.pose);
      }
      else  // Use robot heading instead
      {
        auto map_T_robot = getRobotPose();
        yawToPose(std::atan2(y-map_T_robot.transform.translation.y,x-map_T_robot.transform.translation.x),map_T_waypoint.pose);
      }
    }
  }
  waypoints_->addWaypoint(map_T_waypoint,pause_time,id);
}

void TaskWaypoints::saveWaypoints()
{

  YAML::Emitter config;

  auto waypoints_list = waypoints_->getWaypointsList();
  std::vector<double> map_coordinates(4,0.0);
  std::vector<double> gps_coordinates(4,0.0);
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
      map_coordinates[2] = map_T_waypoint.position.z;
      map_coordinates[3] = getPoseYaw(map_T_waypoint);
      pause_time = waypoints_list[i]->getPauseTime();

      if(gps_map_converter_->isGpsEnabled())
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
          gps_map_converter_->mapToGps(map_T_waypoint,latitude,longitude,yaw);
          latitude_sum += latitude;
          longitude_sum += longitude;
          yaw_sum += yaw;
        }
        gps_coordinates[0] = latitude_sum/n;
        gps_coordinates[1] = longitude_sum/n;
        gps_coordinates[2] = 0.0; // FIXME missing altitude
        gps_coordinates[3] = yaw_sum/n;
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

  ROS_INFO("[TaskWaypoints] Waypoints saved to %s",waypoints_file_.c_str());
}

void TaskWaypoints::loadWaypoints()
{

  ROS_INFO("[TaskWaypoints] Load waypoints from %s",waypoints_file_.c_str());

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
      if(map_coordinates.size()!=4)
      {
        ROS_ERROR("[TaskWaypoints] Wrong map_coords dimensions");
        return;
      }

      if(gps_coordinates.size()!=4)
      {
        ROS_ERROR("[TaskWaypoints] Wrong gps_coords dimensions");
        return;
      }

      if(gps_map_converter_->isGpsEnabled())
      {
        unsigned int n = 5; // Perform an average over n cycles
        double x_sum = 0.0;
        double y_sum = 0.0;
        double yaw_sum = 0.0;
        for(unsigned int i = 0; i<n; i++)
        {
          gps_map_converter_->gpsToMap(gps_coordinates[0],gps_coordinates[1],gps_coordinates[3],map_T_waypoint); // Geographic waypoints use latitude, longitude and heading; altitude is not passed.
          x_sum += map_T_waypoint.position.x;
          y_sum += map_T_waypoint.position.y;
          // Only planar position and yaw are averaged; the resulting z is set to zero.
          yaw_sum += getPoseYaw(map_T_waypoint);
        }
        map_T_waypoint.position.x = x_sum/n;
        map_T_waypoint.position.y = y_sum/n;
        map_T_waypoint.position.z = 0.0;
        yawToPose(yaw_sum/n,map_T_waypoint);
      }
      else
      {
        map_T_waypoint.position.x = map_coordinates[0];
        map_T_waypoint.position.y = map_coordinates[1];
        map_T_waypoint.position.z = map_coordinates[2];
        yawToPose(map_coordinates[2],map_T_waypoint);
      }

      goal.target_pose.header.frame_id = tf_prefix_+MAP_FRAME;
      goal.target_pose.pose.position = map_T_waypoint.position;
      goal.target_pose.pose.orientation = map_T_waypoint.orientation;

      waypoints_->addWaypoint(goal,pause_time,id);
  }
}

void TaskWaypoints::saveExploredMap(std::string mapname)
{
  int threshold_occupied = 65;
  int threshold_free = 25;
  MapSaver map_saver(mapname, maps_path_, threshold_occupied, threshold_free);

  while (!map_saver.mapSaved() && ros::ok())
    ros::spinOnce();

  ROS_INFO("[TaskWaypoints] Waypoint associated map saved to %s", std::string(maps_path_ + "/" + mapname).c_str());
}

void TaskWaypoints::loadExploredMap(std::string mapname)
{

  std::string map_file = maps_path_ + "/" + mapname;

  if (!fs::exists(map_file) || mapname.empty())
  {
    ROS_ERROR("[TaskWaypoints] Map file does not exist: %s", map_file.c_str());
    return;
  }

  // Optionally, kill previous map_server (risky if other nodes depend on it)
  // system("rosnode kill /map_server");

  // Launch map_server with the selected map
  std::string cmd = "rosrun map_server map_server " + map_file + " __name:=map_server &";
  int ret = system(cmd.c_str());

  if (ret == 0)
    ROS_INFO("[TaskWaypoints] Waypoint associated map loaded: %s", map_file.c_str());
  else
    ROS_ERROR("[TaskWaypoints] Failed to load map from: %s", map_file.c_str());

}


}  // namespace
