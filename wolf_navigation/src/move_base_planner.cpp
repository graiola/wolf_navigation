#include "wolf_navigation/move_base_planner.h"
#include "wolf_navigation/task_waypoints.h"

bool compare_priorities (const wolf_navigation::Task* first, const wolf_navigation::Task* second)
{
  return ( first->getPriority() >= second->getPriority() );
}

namespace wolf_navigation
{

MoveBasePlanner::MoveBasePlanner()
{

  #ifdef RT_GUI
  rt_gui::RtGuiClient::getIstance().init("wolf_panel","move_base_planner");
  #endif

  // Create the tasks
  Task::Ptr task_waypoints = std::make_shared<TaskWaypoints>(0,this,"waypoints");
  tasks_.push_back(task_waypoints);

  //Task::Ptr task_waypoints1 = std::make_shared<TaskWaypoints>(1,this,"waypoints1");
  //tasks_.push_back(task_waypoints1);
  //
  //Task::Ptr task_waypoints3 = std::make_shared<TaskWaypoints>(3,this,"waypoints3");
  //tasks_.push_back(task_waypoints3);
}

MoveBasePlanner::~MoveBasePlanner()
{

}

void MoveBasePlanner::loop()
{

  double freq = 250; // FIXME Export
  double dt = 1.0/freq;
  ros::Rate rate(freq);

  while(ros::ok())
  {
    // Check if there is a running task, otherwise clean the running_task_
    bool is_any_running = false;
    if(running_task_.get()!=nullptr)
    {
      for(unsigned int i=0; i<tasks_.size(); i++)
      {
        if(tasks_[i]->getState() == Task::RUNNING)
          is_any_running = true;
      }
      if(!is_any_running)
        running_task_.set(nullptr);
    }

    // Update all tasks
    for(unsigned int i=0; i<tasks_.size(); i++)
      tasks_[i]->update(dt);

    // Get goal and timer of the running task and send it
    // TODO


#ifdef RT_GUI
    rt_gui::RtGuiClient::getIstance().sync();
#endif

    ros::spinOnce();

    rate.sleep();
  }

}

void MoveBasePlanner::requestToRun(Task* task)
{

  if(running_task_.get()!=nullptr)
  {
    if(compare_priorities(task,running_task_.get()))
    {
      // running task becomes paused
      running_task_.get()->changeState(Task::PAUSED);
      // new task becomes running
      task->changeState(Task::RUNNING);
      running_task_.set(task);

      // clean current goals and timers
      // TODO
    }
  }
  else // no running task
  {
    running_task_.set(task);
    running_task_.get()->changeState(Task::RUNNING);
  }
}


}  // namespace
