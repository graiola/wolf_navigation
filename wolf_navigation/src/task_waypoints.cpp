#include "wolf_navigation/task_waypoints.h"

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
}

TaskWaypoints::~TaskWaypoints()
{

}

void TaskWaypoints::onIdle()
{
  std::cout << task_name_ << " Idle" << std::endl;
}

void TaskWaypoints::onPaused()
{
  std::cout << task_name_ << " Paused" << std::endl;
}

void TaskWaypoints::onRunning()
{
  std::cout << task_name_ << " Running" << std::endl;
}

void TaskWaypoints::onFinished()
{
  std::cout << task_name_ << " Finished" << std::endl;
}


}  // namespace
