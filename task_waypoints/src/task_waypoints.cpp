#include "task_waypoints/task_waypoints.h"
#include <task_interface/task_manager.h>

#include <yaml-cpp/yaml.h>
#include <robot_localization/navsat_conversions.h>
#include <tf2_ros/transform_listener.h>
#include <sensor_msgs/NavSatFix.h>

using namespace task_interface;

namespace task_waypoints
{

void TaskWaypoints::init(unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{

  Task::init(priority,task_manager,task_name);

  nh_.param("patrol_mode", patrol_mode_, false);
  std::string waypoints_topic = "/waypoints";
  nh_.getParam("waypoints_topic", waypoints_topic);
  waypoints_file_ = "/tmp/waypoints.yaml";
  nh_.getParam("waypoints_file", waypoints_file_);
  nh_.param("outdoor_nav", outdoor_nav_, false);
  std::string gps_topic = "/gps/fix";
  nh_.getParam("gps_topic", gps_topic);

  #ifdef RT_GUI
  if(spawn_interface_ && rt_gui::RtGuiClient::getIstance().isInitialized())
  {
    rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Patrol mode"),&patrol_mode_);
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Save waypoints"),boost::bind(&TaskWaypoints::saveWaypoints ,this));
    rt_gui::RtGuiClient::getIstance().addTrigger(getTaskName(),std::string("Load waypoints"),boost::bind(&TaskWaypoints::loadWaypoints ,this));
  }
  #endif

  if(outdoor_nav_)
  {
    // Get the utm zone if we are performing outdoor navigation
    auto gps_msg = ros::topic::waitForMessage<sensor_msgs::NavSatFix>(gps_topic,nh_,ros::Duration(20.0));
    if(gps_msg != nullptr)
    {
      // Get the UTM zone from the GPS signal
      double utm_y, utm_x;
      RobotLocalization::NavsatConversions::LLtoUTM(gps_msg->latitude, gps_msg->longitude, utm_y, utm_x, utm_zone_);
    }
    else
    {
      ROS_ERROR("Can not retrieve utm zone from the GPS topic, be sure that %s is being published",gps_topic.c_str());
      return;
    }
  }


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

      // FIXME move transformations in a dedicated function
      if(outdoor_nav_)
      {
        tf2_ros::Buffer tf_buffer;
        tf2_ros::TransformListener tf_listener(tf_buffer);
        geometry_msgs::Pose utm_T_waypoint;
        geometry_msgs::TransformStamped utm_T_map;

        try
        {
          utm_T_map = tf_buffer.lookupTransform("utm", "map", ros::Time(0), ros::Duration(5.0));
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
                                                      gps_coordinates[0],  // lat
                                                      gps_coordinates[1]); // long
      }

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

  ROS_INFO("Waypoints saved to %s",waypoints_file_.c_str());
}

void TaskWaypoints::loadWaypoints()
{

  ROS_INFO("Load waypoints from %s",waypoints_file_.c_str());

  move_base_msgs::MoveBaseGoal goal;
  tf2::Quaternion q;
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

      // FIXME move transformations in a dedicated function
      if(outdoor_nav_)
      {
        tf2_ros::Buffer tf_buffer;
        tf2_ros::TransformListener tf_listener(tf_buffer);
        geometry_msgs::Pose utm_T_waypoint;
        geometry_msgs::TransformStamped map_T_utm;

        try
        {
          map_T_utm = tf_buffer.lookupTransform("map", "utm", ros::Time(0), ros::Duration(5.0));
        }
        catch (tf2::TransformException &ex)
        {
          ROS_ERROR("%s",ex.what());
          return;
        }

        double utm_x, utm_y;
        RobotLocalization::NavsatConversions::LLtoUTM(gps_coordinates[0], // lat
                                                      gps_coordinates[1], // long
                                                      utm_y,
                                                      utm_x,
                                                      utm_zone_);

        utm_T_waypoint.position.x = utm_x;
        utm_T_waypoint.position.y = utm_y;
        utm_T_waypoint.position.z = 0.0;
        utm_T_waypoint.orientation.w = 1.0;
        utm_T_waypoint.orientation.x = 0.0;
        utm_T_waypoint.orientation.y = 0.0;
        utm_T_waypoint.orientation.z = 0.0;


        tf2::doTransform(utm_T_waypoint,map_T_waypoint,map_T_utm);

        // FIXME
        // how do I compute the yaw from GPS/UTM?
        map_T_waypoint.orientation.w = 1.0;
        map_T_waypoint.orientation.x = 0.0;
        map_T_waypoint.orientation.y = 0.0;
        map_T_waypoint.orientation.z = 0.0;

      }
      else
      {
        //goal.target_pose.header.frame_id = "map";
        //goal.target_pose.pose.position.x = map_coordinates[0];
        //goal.target_pose.pose.position.y = map_coordinates[1];
        //goal.target_pose.pose.position.z = 0;
        //q.setRPY(0.0,0.0,map_coordinates[2]);
        //goal.target_pose.pose.orientation.w = q.w();
        //goal.target_pose.pose.orientation.x = q.x();
        //goal.target_pose.pose.orientation.y = q.y();
        //goal.target_pose.pose.orientation.z = q.z();
        map_T_waypoint.position.x = map_coordinates[0];
        map_T_waypoint.position.y = map_coordinates[1];
        map_T_waypoint.position.z = 0;
        q.setRPY(0.0,0.0,map_coordinates[2]);
        map_T_waypoint.orientation.w = q.w();
        map_T_waypoint.orientation.x = q.x();
        map_T_waypoint.orientation.y = q.y();
        map_T_waypoint.orientation.z = q.z();
      }

      goal.target_pose.header.frame_id = "map";
      goal.target_pose.pose.position = map_T_waypoint.position;
      goal.target_pose.pose.orientation = map_T_waypoint.orientation;

      waypoints_->addWaypoint(goal,id);
  }
}


}  // namespace
