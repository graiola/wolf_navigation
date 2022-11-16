#include "task_homing/task_homing.h"
#include <task_interface/task_manager.h>

using namespace task_interface;

namespace task_homing
{

void TaskHoming::init(unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{

  Task::init(priority,task_manager,task_name);

  battery_level_visual_ = "100%";
  battery_level_ = 100.0;

  nh_.param("battery_control", battery_control_, true);
  nh_.param("battery_level_trigger", battery_level_trigger_, 10.0);
  std::string battery_topic = "/battery_state";
  nh_.param("battery_topic", battery_topic);
  std::string home_topic = "/home";
  nh_.param("home_topic", home_topic);

  #ifdef RT_GUI
  if(rt_gui::RtGuiClient::getIstance().isInitialized())
  {
    rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Battery control"),&battery_control_);
    rt_gui::RtGuiClient::getIstance().addLabel(getTaskName(),std::string("Battery level"),&battery_level_visual_);
  }
  #endif

  interactive_marker_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>("home");
  battery_sub_ = nh_.subscribe(battery_topic, 10, &TaskHoming::batteryStateCallback, this);
  add_home_sub_ = nh_.subscribe(home_topic, 10, &TaskHoming::addHomeCallback, this);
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
    ROS_WARN("home navpoint has not been defined!");
    setTrigger(Task::IDLE);
  }
}

void TaskHoming::onFinished()
{
}

void TaskHoming::entryIdle()
{
}

void TaskHoming::entryPaused()
{
}

void TaskHoming::entryRunning()
{
  ROS_INFO("going back home");
}

void TaskHoming::entryFinished()
{
  ROS_INFO("reached home navpoint");
}

void TaskHoming::batteryStateCallback(const sensor_msgs::BatteryState::ConstPtr &msg)
{
  // http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/BatteryState.html
  battery_level_ = static_cast<double>(msg->percentage); // we assume it is between 0 and 100
  battery_level_visual_ = std::to_string(battery_level_) + "%";
  if(battery_level_ <= battery_level_trigger_ && state_ != Task::RUNNING)
    setTrigger(Task::RUNNING);
}

void TaskHoming::addHomeCallback(const geometry_msgs::PoseStamped &home)
{
  move_base_msgs::MoveBaseGoal goal;
  std_msgs::ColorRGBA color;
  // fill in the navigation goal message
  goal.target_pose.header.frame_id    = home.header.frame_id;
  goal.target_pose.header.stamp       = home.header.stamp;
  goal.target_pose.pose.position.x    = home.pose.position.x;
  goal.target_pose.pose.position.y    = home.pose.position.y;
  goal.target_pose.pose.position.z    = 0.0;
  goal.target_pose.pose.orientation.x = home.pose.orientation.x;
  goal.target_pose.pose.orientation.y = home.pose.orientation.y;
  goal.target_pose.pose.orientation.z = home.pose.orientation.z;
  goal.target_pose.pose.orientation.w = home.pose.orientation.w;
  color.a = 1.0;
  color.r = 0.0;
  color.g = 1.0;
  color.b = 0.0;
  home_ = std::make_shared<Navpoint>(0,goal,interactive_marker_server_,"home",0.0,1.0,0.0);
  interactive_marker_server_->insert(home_->getInteractiveMarker());
  interactive_marker_server_->applyChanges();
}


}  // namespace
