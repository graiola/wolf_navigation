#include "task_waypoints/task_waypoints.h"
#include <task_interface/task_manager.h>

using namespace task_interface;

namespace task_waypoints
{

void TaskWaypoints::init(unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{

  Task::init(priority,task_manager,task_name);

  nh_.param("patrol_mode", patrol_mode_, false);
  std::string waypoints_topic = "/waypoints";
  nh_.param("waypoints_topic", waypoints_topic);

  #ifdef RT_GUI
  if(spawn_interface_ && rt_gui::RtGuiClient::getIstance().isInitialized())
    rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Patrol mode"),&patrol_mode_);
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


}  // namespace
