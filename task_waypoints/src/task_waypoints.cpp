#include "task_waypoints/task_waypoints.h"
#include <task_interface/task_manager.h>

#include <yaml-cpp/yaml.h>

using namespace task_interface;

namespace task_waypoints
{

void TaskWaypoints::init(unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{

  Task::init(priority,task_manager,task_name);

  nh_.param("patrol_mode", patrol_mode_, false);
  std::string waypoints_topic = "/waypoints";
  nh_.param("waypoints_topic", waypoints_topic);
  waypoints_file_ = "/tmp/waypoints";
  nh_.param("waypoints_file", waypoints_file_);

  #ifdef RT_GUI
  if(spawn_interface_ && rt_gui::RtGuiClient::getIstance().isInitialized())
  {
    rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Patrol mode"),&patrol_mode_);
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Save waypoints"),boost::bind(&TaskWaypoints::saveWaypoints ,this));
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Load waypoints"),boost::bind(&TaskWaypoints::loadWaypoints ,this));
  }
  #endif

  waypoints_.reset(new Waypoints(waypoints_topic));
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

void TaskWaypoints::saveWaypoints()
{

  YAML::Emitter config;

  auto waypoints_list = waypoints_->getWaypointsList();
  std::vector<double> map_coordinates(3,0.0);
  std::vector<double> gps_coordinates(3,0.0);

  config << YAML::BeginMap;
  config << YAML::Key << "waypoints" << YAML::Value;
  config << YAML::BeginSeq;
  for(unsigned int i = 0; i < waypoints_list.size(); i++)
  {
      auto current_goal = waypoints_list[i]->getGoal();
      map_coordinates[0] = current_goal.target_pose.pose.position.x;
      map_coordinates[1] = current_goal.target_pose.pose.position.y;
      map_coordinates[2] = current_goal.target_pose.pose.position.z;

      config << YAML::BeginMap;
      config << YAML::Key << "id" << YAML::Value << waypoints_list[i]->getId();
      config << YAML::Key << "map_coords" << YAML::Flow << map_coordinates;
      config << YAML::Key << "gps_coords" << YAML::Flow << gps_coordinates;
      config << YAML::EndMap;
  }
  config << YAML::EndSeq;
  config << YAML::EndMap;

  std::ofstream fout(waypoints_file_);
  fout << config.c_str();
}

void TaskWaypoints::loadWaypoints()
{

  move_base_msgs::MoveBaseGoal goal;
  tf2::Quaternion q;

  waypoints_->removeAllWaypoints();

  YAML::Node config = YAML::LoadFile(waypoints_file_);
  const YAML::Node& waypoints = config["waypoints"];
  for (YAML::const_iterator it = waypoints.begin(); it != waypoints.end(); ++it)
  {
      const YAML::Node& waypoint = *it;
      unsigned int id                     = waypoint["id"].as<unsigned int>();
      std::vector<double> map_coordinates = waypoint["map_coords"].as<std::vector<double>>();
      std::vector<double> gps_coordinates = waypoint["gps_coords"].as<std::vector<double>>();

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

      //if(outdoor_waypoints)
      goal.target_pose.header.frame_id = "map";
      goal.target_pose.pose.position.x = map_coordinates[0];
      goal.target_pose.pose.position.y = map_coordinates[1];
      goal.target_pose.pose.position.z = map_coordinates[2];
      q.setRPY(0.0,0.0,map_coordinates[2]);
      goal.target_pose.pose.orientation.w = q.w();
      goal.target_pose.pose.orientation.x = q.x();
      goal.target_pose.pose.orientation.y = q.y();
      goal.target_pose.pose.orientation.z = q.z();

      waypoints_->addWaypoint(goal,id);
  }
}


}  // namespace
