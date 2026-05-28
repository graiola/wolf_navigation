#include "task_homing/task_homing.h"
#include <task_interface/task_manager.h>
#include <cmath>

using namespace task_interface;

namespace task_homing
{

#define MAP_FRAME "map"

void TaskHoming::init(const ros::NodeHandle& nh, unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{

  Task::init(nh,priority,task_manager,task_name);

  initial_home_set_ = false;
  has_home_pose_ = false;
  battery_level_visual_ = "100%";
  battery_level_ = 100.0;

  battery_control_ = true;
  nh_.getParam("battery_control", battery_control_);
  battery_level_trigger_ = 10.0;
  nh_.getParam("battery_level_trigger", battery_level_trigger_);
  std::string battery_state_topic = "/battery_state";
  nh_.getParam("battery_state_topic", battery_state_topic);
  std::string battery_level_topic = "/battery_level";
  nh_.getParam("battery_level_topic", battery_level_topic);
  std::string home_topic = "/home";
  nh_.getParam("home_topic", home_topic);
  std::string home_pose_topic;
  if (!nh_.getParam("home_pose_topic", home_pose_topic) || home_pose_topic.empty())
  {
    home_pose_topic = home_topic;
    while (!home_pose_topic.empty() && home_pose_topic.back() == '/')
    {
      home_pose_topic.pop_back();
    }
    home_pose_topic += "/current";
  }

  #ifdef RT_GUI
  if(spawn_interface_)
  {
    rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Battery control"),&battery_control_);
    rt_gui::RtGuiClient::getIstance().addLabel(getTaskName(),std::string("Battery level"),&battery_level_visual_);
  }
  #endif

  interactive_marker_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>("home");
  battery_state_sub_ = nh_.subscribe(battery_state_topic, 10, &TaskHoming::batteryStateCallback, this);
  battery_level_sub_ = nh_.subscribe(battery_level_topic, 10, &TaskHoming::batteryLevelCallback, this);
  add_home_sub_ = nh_.subscribe(home_topic, 10, &TaskHoming::addHomeCallback, this);
  set_home_srv_ = nh_.advertiseService("set_home", &TaskHoming::setHomeCB, this);
  home_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(home_pose_topic, 1, true);
  ROS_INFO_STREAM("[TaskHoming] Publishing home pose on " << home_pose_topic);

  double home_pose_publish_rate = 1.0;
  nh_.param("home_pose_publish_rate", home_pose_publish_rate, home_pose_publish_rate);
  if (home_pose_publish_rate > 0.0)
  {
    home_pose_pub_timer_ = nh_.createTimer(
      ros::Duration(1.0 / home_pose_publish_rate),
      &TaskHoming::publishHomePoseTimerCallback,
      this);
    ROS_INFO_STREAM("[TaskHoming] Re-publishing home pose at " << home_pose_publish_rate << " Hz");
  }
  else
  {
    ROS_INFO("[TaskHoming] Periodic home pose re-publish disabled (home_pose_publish_rate <= 0)");
  }
}

TaskHoming::~TaskHoming()
{
}

void TaskHoming::onIdle()
{
}

void TaskHoming::onPaused()
{
}

void TaskHoming::onRunning()
{
  if(home_ != nullptr)
  {
    goal_ = home_->getGoal();
    pause_time_ = home_->getPauseTime();

    if (task_manager_->isGoalReached())
      setTrigger(Task::FINISHED);
  }
  else
  {
    ROS_WARN("[TaskHoming] Home navpoint has not been defined!");
    setTrigger(Task::IDLE);
  }
}

void TaskHoming::onFinished()
{
}

void TaskHoming::entryIdle()
{
  if(!initial_home_set_)
  {
    geometry_msgs::TransformStamped map_T_base = getRobotPose();
    geometry_msgs::PoseStamped initial_robot_pose;
    initial_robot_pose.pose.position.x = map_T_base.transform.translation.x;
    initial_robot_pose.pose.position.y = map_T_base.transform.translation.y;
    initial_robot_pose.pose.position.z = map_T_base.transform.translation.z;
    initial_robot_pose.pose.orientation = map_T_base.transform.rotation;
    initial_robot_pose.pose.position.x += 0.01; // otherwise move base gets stupid when the goal is (0,0)
    initial_robot_pose.header.stamp = ros::Time::now();
    initial_robot_pose.header.frame_id = tf_prefix_ + MAP_FRAME;
    addHomeCallback(initial_robot_pose);
    initial_home_set_ = true;
  }
}

void TaskHoming::entryPaused()
{
}

void TaskHoming::entryRunning()
{
  ROS_INFO("[TaskHoming] Going back home");
}

void TaskHoming::entryFinished()
{
  ROS_INFO("[TaskHoming] Reached home navpoint");
}

bool TaskHoming::canStart(std::string& reason) const
{
  if (!has_home_pose_ || home_ == nullptr)
  {
    reason = "Home pose not set";
    return false;
  }
  return true;
}

void TaskHoming::batteryStateCallback(const sensor_msgs::BatteryState::ConstPtr &msg)
{
  // http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/BatteryState.html
  battery_level_ = static_cast<double>(msg->percentage); // we assume it is between 0 and 100
  battery_level_visual_ = std::to_string(battery_level_) + "%";
  if(battery_level_ <= battery_level_trigger_ && state_ != Task::RUNNING)
    setTrigger(Task::RUNNING);
}

void TaskHoming::batteryLevelCallback(const std_msgs::Float32::ConstPtr &msg)
{
  battery_level_ = static_cast<double>(msg->data); // we assume it is between 0 and 100
  battery_level_visual_ = std::to_string(battery_level_) + "%";
  if(battery_level_ <= battery_level_trigger_ && state_ != Task::RUNNING)
    setTrigger(Task::RUNNING);
}

bool TaskHoming::hasValidHomePose(const geometry_msgs::PoseStamped& home, std::string& reason) const
{
  if (home.header.frame_id.empty())
  {
    reason = "Home pose frame_id is empty";
    return false;
  }

  const auto& p = home.pose.position;
  const auto& q = home.pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
  {
    reason = "Home pose contains non-finite values";
    return false;
  }

  return true;
}

bool TaskHoming::setHome(const geometry_msgs::PoseStamped& home, std::string& reason)
{
  if (!hasValidHomePose(home, reason))
  {
    return false;
  }

  move_base_msgs::MoveBaseGoal goal;
  // fill in the navigation goal message
  goal.target_pose.header.frame_id    = home.header.frame_id;
  goal.target_pose.header.stamp       = home.header.stamp;
  goal.target_pose.pose.position.x    = home.pose.position.x;
  goal.target_pose.pose.position.y    = home.pose.position.y;
  goal.target_pose.pose.position.z    = home.pose.position.z;
  goal.target_pose.pose.orientation.x = home.pose.orientation.x;
  goal.target_pose.pose.orientation.y = home.pose.orientation.y;
  goal.target_pose.pose.orientation.z = home.pose.orientation.z;
  goal.target_pose.pose.orientation.w = home.pose.orientation.w;
  // Make a navpoint with the name home, green color and that is not movable and doesn't have a menu
  home_ = std::make_shared<Navpoint>(0,goal,interactive_marker_server_,tf_prefix_+"home",0.0,1.0,0.0,false,false);
  interactive_marker_server_->insert(home_->getInteractiveMarker());
  interactive_marker_server_->applyChanges();

  geometry_msgs::PoseStamped home_pose_msg = home;
  home_pose_msg.header.stamp = ros::Time::now();
  home_pose_msg_ = home_pose_msg;
  has_home_pose_ = true;
  home_pose_pub_.publish(home_pose_msg);

  reason = "Home pose accepted";
  return true;
}

bool TaskHoming::setHomeCB(wolf_msgs::SetPoseStampedRequest& req, wolf_msgs::SetPoseStampedResponse& res)
{
  res.success = setHome(req.pose, res.message);
  return true;
}

void TaskHoming::addHomeCallback(const geometry_msgs::PoseStamped &home)
{
  std::string reason;
  if (!setHome(home, reason))
  {
    ROS_WARN_STREAM("[TaskHoming] Rejected home pose: " << reason);
  }
}

void TaskHoming::publishHomePoseTimerCallback(const ros::TimerEvent &)
{
  if (!has_home_pose_)
  {
    return;
  }

  geometry_msgs::PoseStamped republished_home_pose = home_pose_msg_;
  republished_home_pose.header.stamp = ros::Time::now();
  home_pose_pub_.publish(republished_home_pose);
}


}  // namespace
