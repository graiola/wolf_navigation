#include "wolf_navigation/tasks/waypoints/task_waypoints.h"
#include "wolf_navigation/move_base_planner.h"

#include <iostream>

namespace wolf_navigation
{

TaskWaypoints::TaskWaypoints(unsigned int priority, MoveBasePlanner* move_base_planner, const std::string& task_name)
  :Task(priority,move_base_planner,task_name)
  ,patrol_mode_(false)
{
  #ifdef RT_GUI
  rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Patrol mode"),&patrol_mode_);
  #endif

  waypoints_.reset(new Waypoints());
}

TaskWaypoints::~TaskWaypoints()
{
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

      if (move_base_planner_->isGoalReached())
      {
        if(patrol_mode_)
          waypoints_->moveToNextWaypoint();
        else
          waypoints_->removeWaypoint(id);
        ROS_INFO("reached waypoint %i",id);
      }
      else if (move_base_planner_->isGoalAborted())
      {
        ROS_WARN("can not reach waypoint %i, aborted",id);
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
  ROS_INFO("reset all waypoints");
  waypoints_->removeAllWaypoints();
}

void TaskWaypoints::entryPaused()
{
  ROS_INFO("stop tracking the current waypoint");
}

void TaskWaypoints::entryRunning()
{
  ROS_INFO("start tracking waypoints");
}

void TaskWaypoints::entryFinished()
{
  ROS_INFO("finished tracking waypoints");
}


}  // namespace
