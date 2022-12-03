#include "task_interface/task_manager.h"

#include <pluginlib/class_loader.h>

inline bool compare_priorities (const task_interface::Task* first, const task_interface::Task* second)
{
  return ( first->getPriority() >= second->getPriority() );
}

namespace task_interface
{

TaskManager::TaskManager(const double &freq)
  :timer_(0.0)
  ,goal_reached_(false)
  ,goal_aborted_(false)
  ,same_goal_(false)
  ,freq_(freq)
{
#ifdef RT_GUI
  rt_gui::RtGuiClient::getIstance().init("wolf_panel","task_interface");
#endif
  task_loader_.reset(new pluginlib::ClassLoader<Task>("task_interface", "task_interface::Task"));
  move_base_.reset(new MoveBaseClient("move_base", true));
}

TaskManager::TaskManager(const std::vector<TaskInfo>& tasks, const double &freq)
  :TaskManager(freq)
{
  for(unsigned int i=0;i<tasks.size();i++)
    loadTask(tasks[i]);
}

TaskManager::~TaskManager()
{
  // http://wiki.ros.org/pluginlib/Troubleshooting
  for(unsigned int i=0;i<tasks_.size();i++)
    tasks_[i].reset();
}

bool TaskManager::loadTask(const TaskInfo& task)
{
  try
  {
    ROS_INFO("Loading plugin %s with name %s and priority %i",task.plugin_.c_str(),task.name_.c_str(),task.priority_);
    tasks_.push_back(task_loader_->createInstance(task.plugin_));
    tasks_.back()->init(task.priority_,this,task.name_);

  }
  catch(pluginlib::PluginlibException& ex)
  {
    ROS_ERROR("The %s plugin failed to load for some reason. Error: %s", task.plugin_.c_str(), ex.what());
    return false;
  }
  return true;
}

void TaskManager::loop()
{

  double dt = 1.0/freq_;
  ros::Rate rate(freq_);

  while(ros::ok())
  {
    // check if there is a running task, otherwise clean the running_task_
    bool is_any_running = false;
    if(running_task_.get()!=nullptr)
    {
      for(unsigned int i=0; i<tasks_.size(); i++)
      {
        if(tasks_[i]->getState() == Task::RUNNING)
          is_any_running = true;
      }
      if(!is_any_running)
      {
        running_task_.set(nullptr);
        reset();
      }
    }

    // update all tasks
    for(unsigned int i=0; i<tasks_.size(); i++)
      tasks_[i]->update(dt);

    move_base_msgs::MoveBaseGoal goal = move_base_msgs::MoveBaseGoal();
    double pause_time = 0.0;

    if(running_task_.get()!=nullptr)
    {
      goal = running_task_.get()->getGoal();
      pause_time = running_task_.get()->getPauseTime();

      // check if we are pursuing the same goal
      same_goal_ = prev_goal_ == goal;

      if(!same_goal_ && timer_ <= 0.0)
      {
        ROS_DEBUG("moving to: [%f %f %f]",goal.target_pose.pose.position.x,goal.target_pose.pose.position.y,goal.target_pose.pose.position.z);
        move_base_->sendGoal(goal);
        timer_ = pause_time;
        prev_goal_ = goal;
      }
      else if(move_base_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) // We are on goal, let's decrease the wait timer
      {
        timer_= timer_ - dt;
      }

      // update the triggers
      goal_reached_ = goal_reached_trigger_.update(move_base_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED);
      goal_aborted_ = goal_aborted_trigger_.update(move_base_->getState() == actionlib::SimpleClientGoalState::ABORTED);
    }

#ifdef RT_GUI
    rt_gui::RtGuiClient::getIstance().sync();
#endif

    ros::spinOnce();

    rate.sleep();
  }

}

void TaskManager::requestToRun(Task* task)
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
      reset();
    }
  }
  else // no running task
  {
    running_task_.set(task);
    running_task_.get()->changeState(Task::RUNNING);
  }
}

void TaskManager::reset()
{
  move_base_->cancelAllGoals();
  timer_ = 0.0;
  prev_goal_ = move_base_msgs::MoveBaseGoal();
}

bool TaskManager::isGoalReached()
{
  return goal_reached_;
}

bool TaskManager::isGoalAborted()
{
  return goal_aborted_;
}

bool TaskManager::isGoalChanged()
{
  return same_goal_;
}


}  // namespace
