#include "wolf_navigation/move_base_planner.h"

#include "wolf_navigation/task_waypoints.h"

// comparison, not case sensitive.
bool compare_priorities (const wolf_navigation::TaskInterface::Ptr& first, const wolf_navigation::TaskInterface::Ptr& second)
{
  return ( first.getPriority() <= second.getPriority() );
}

namespace wolf_navigation
{

MoveBasePlanner::MoveBasePlanner()
{
  // Create the tasks
  TaskWaypoints::Ptr task_waypoints;
  tasks_.push_back(task_waypoints);


}

void MoveBasePlanner::loop()
{

  double freq = 250;
  double dt = 1.0/freq;
  ros::Rate rate(freq);

  while(ros::ok())
  {

    // Sort based on priorities
    std::sort(tasks_.begin(),tasks_.end(),compare_priorities);
    // Update the higher priority running task
    for(unsigned int i=0; i<tasks_; i++)
      if(tasks_[i]->getState() == TaskInterface::RUNNING)
        tasks_[i]->update(dt);


    rate.sleep();

  }


}


}  // namespace
