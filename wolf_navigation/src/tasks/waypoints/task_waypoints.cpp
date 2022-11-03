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
  //std::cout << task_name_ << " onIdle" << std::endl;
}

void TaskWaypoints::onPaused()
{
  //std::cout << task_name_ << " onPaused" << std::endl;
}

void TaskWaypoints::onRunning()
{
  //std::cout << task_name_ << " onRunning" << std::endl;
  if(waypoints_->getNumberOfWaypoints())
  {
    auto id = waypoints_->getCurrentWaypointId();
    if(id != -1)
    {

      goal_ = waypoints_->getCurrentWaypointGoal();
      pause_time_ = waypoints_->getCurrentWaypointPauseTime();

      if (move_base_planner_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
      {
        if(patrol_mode_)
          waypoints_->moveToNextWaypoint();
        else
          waypoints_->removeWaypoint(id);
        ROS_INFO("reached waypoint %i",id);

        goal_ = waypoints_->getCurrentWaypointGoal();
        pause_time_ = waypoints_->getCurrentWaypointPauseTime();
      }
      else if (move_base_planner_->getState() == actionlib::SimpleClientGoalState::ABORTED)
      {
        ROS_WARN("can not reach waypoint %i, aborted",id);
        setTrigger(Task::PAUSED);
      }
    }
  }
}

void TaskWaypoints::onFinished()
{
  //std::cout << task_name_ << " onFinished" << std::endl;
}

void TaskWaypoints::entryIdle()
{
  ROS_INFO("reset all waypoints");
  move_base_planner_->cancelGoal();
  waypoints_->removeAllWaypoints();
  //std::cout << task_name_ << " entryIdle" << std::endl;
}

void TaskWaypoints::entryPaused()
{
  ROS_INFO("stop tracking the current waypoint");
  move_base_planner_->cancelGoal();
}

void TaskWaypoints::entryRunning()
{
  ROS_INFO("start tracking waypoints");
  //std::cout << task_name_ << " entryRunning" << std::endl;
}

void TaskWaypoints::entryFinished()
{
  ROS_INFO("finished tracking waypoints");
  //std::cout << task_name_ << " entryFinished" << std::endl;
}


}  // namespace
