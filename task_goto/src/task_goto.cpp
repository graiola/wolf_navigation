#include "task_goto/task_goto.h"
#include <task_interface/task_manager.h>

using namespace task_interface;

namespace task_goto
{

void TaskGoto::init(const ros::NodeHandle& nh, unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{
  Task::init(nh,priority,task_manager,task_name);

  pose_sub_ = nh_.subscribe("pose", 1, &TaskGoto::poseCallback, this);
  gps_sub_  = nh_.subscribe("gps", 1, &TaskGoto::gpsCallback, this);
}

TaskGoto::~TaskGoto()
{
}

void TaskGoto::onIdle()
{
}

void TaskGoto::onPaused()
{
}

void TaskGoto::onRunning()
{
  if (task_manager_->isGoalReached())
    setTrigger(Task::FINISHED);
  else if(task_manager_->isGoalAborted())
    setTrigger(Task::IDLE);
}

void TaskGoto::onFinished()
{
}

void TaskGoto::entryIdle()
{
}

void TaskGoto::entryPaused()
{
}

void TaskGoto::entryRunning()
{
}

void TaskGoto::entryFinished()
{
}

void TaskGoto::poseCallback(const geometry_msgs::PoseStamped& pose)
{
  goal_.target_pose = pose;
  pause_time_ = 0.0;
  setTrigger(Task::RUNNING);
}

void TaskGoto::gpsCallback(const sensor_msgs::NavSatFix& gps)
{

}

}  // namespace
