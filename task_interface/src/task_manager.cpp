#include "task_interface/task_manager.h"

#include <pluginlib/class_loader.h>

inline bool compare_priorities (const task_interface::Task* first, const task_interface::Task* second)
{
  return ( first->getPriority() >= second->getPriority() );
}

namespace task_interface
{

TaskManager::TaskManager(const ros::NodeHandle& nh, const double &freq)
  :timer_(0.0)
  ,goal_reached_(false)
  ,goal_aborted_(false)
  ,same_goal_(false)
  ,freq_(freq)
  ,nh_(nh)
  ,paused_running_task_(nullptr)
{
#ifdef RT_GUI
  rt_gui::RtGuiClient::getIstance().init("/wolf_panel",nh_.getNamespace());
#endif
  task_loader_.reset(new pluginlib::ClassLoader<Task>("task_interface", "task_interface::Task"));
  move_base_.reset(new MoveBaseClient("move_base", true));
  load_task_   = nh_.advertiseService("load_task",   &TaskManager::loadTaskService,   this);
  unload_task_ = nh_.advertiseService("unload_task", &TaskManager::unloadTaskService, this);
  pause_running_task_   = nh_.advertiseService("pause_running_task",   &TaskManager::pauseRunningTaskService,  this);
  resume_running_task_  = nh_.advertiseService("resume_running_task",  &TaskManager::resumeRunningTaskService, this);
}

TaskManager::TaskManager(const ros::NodeHandle& nh, const std::vector<TaskInfo>& tasks, const double &freq)
  :TaskManager(nh,freq)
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

  std::lock_guard<std::mutex> lg(mtx_);

  try
  {
    ROS_INFO("[TaskManager] Loading plugin %s with name %s and priority %i",task.plugin_.c_str(),task.name_.c_str(),task.priority_);

    // check if name exists
    for(unsigned int i=0;i<tasks_.size();i++)
      if(tasks_[i]->getTaskName() == task.name_)
      {
        ROS_WARN("[TaskManager] Task %s already exists!", task.name_.c_str());
        return true;
      }

    tasks_.push_back(task_loader_->createInstance(task.plugin_));
    tasks_.back()->init(nh_,task.priority_,this,task.name_);

  }
  catch(pluginlib::PluginlibException& ex)
  {
    ROS_ERROR("[TaskManager] The %s plugin failed to load for some reason. Error: %s", task.plugin_.c_str(), ex.what());
    return false;
  }
  return true;
}

bool TaskManager::unloadTask(const std::string& task_name)
{
  std::lock_guard<std::mutex> lg(mtx_);

  ROS_INFO("[TaskManager] Unloading plugin with name %s",task_name.c_str());

  // first check if we are trying to remove the running task,
  // in this case throw a warning
  if(running_task_.get() && running_task_.get()->getTaskName() == task_name)
  {
    ROS_WARN("[TaskManager] Trying to unload a running task, abort");
    return true;
  }

  // check if name and plugin exists and remove task
  int idx_to_remove = -1;
  for(unsigned int i=0;i<tasks_.size();i++)
  {
    if(tasks_[i]->getTaskName() == task_name)
    {
      idx_to_remove = static_cast<int>(i);
      break;
    }
  }

  if(idx_to_remove>=0)
  {
    tasks_.erase(tasks_.begin()+idx_to_remove);
    return true;
  }
  else
  {
    ROS_WARN("[TaskManager] Task %s does not exists!", task_name.c_str());
    return true;
  }

  return true;
}

void TaskManager::loop()
{

  double dt = 1.0/freq_;
  ros::Rate rate(freq_);

  while(ros::ok())
  {

    mtx_.lock();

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


    mtx_.unlock();

    move_base_msgs::MoveBaseGoal goal = move_base_msgs::MoveBaseGoal();
    double pause_time = 0.0;

    if(running_task_.get()!=nullptr)
    {
      goal = running_task_.get()->getGoal();
      pause_time = running_task_.get()->getPauseTime();

      // check if we are pursuing the same goal
      same_goal_ = prev_goal_ == goal;

      if(!same_goal_ && timer_ <= 0.0) // Move to the new goal
      {
        ROS_DEBUG("[TaskManager] Moving to: [%f %f %f]",goal.target_pose.pose.position.x,goal.target_pose.pose.position.y,goal.target_pose.pose.position.z);
        move_base_->sendGoal(goal);
        prev_goal_ = goal;
      }
      else if(move_base_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED) // We are on goal, let's decrease the wait timer
      {
        timer_= timer_ - dt;
      }
      else // Nothing to do, update the timer if it is changed
      {
        timer_ = pause_time;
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
  if(task!=nullptr)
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

bool TaskManager::loadTaskService(wolf_msgs::TaskInfo::Request &req, wolf_msgs::TaskInfo::Response &res)
{
  TaskInfo task(req.plugin,req.name,req.priority);
  res.success = loadTask(task);
  return res.success;
}

bool TaskManager::unloadTaskService(wolf_msgs::TaskName::Request &req, wolf_msgs::TaskName::Response &res)
{
  res.success = unloadTask(req.name);
  return res.success;
}

bool TaskManager::pauseRunningTaskService(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res)
{
  if(running_task_.get()!=nullptr)
  {
    paused_running_task_ = running_task_.get();
    running_task_.get()->changeState(Task::PAUSED);
  }
  else
    ROS_WARN("[TaskManager] Nothing to pause");
  return true;
}

bool TaskManager::resumeRunningTaskService(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res)
{
  if(paused_running_task_!=nullptr)
  {
    requestToRun(paused_running_task_);
    paused_running_task_ = nullptr;
  }
  else
    ROS_WARN("[TaskManager] Nothing to resume");
  return true;
}

void TaskManager::resetAllTasks()
{
  for(unsigned int i=0; i<tasks_.size(); i++)
    tasks_[i]->changeState(Task::IDLE);
}

void TaskManager::resetLowerPriorityTasks(const unsigned int& priority)
{
  for(unsigned int i=0; i<tasks_.size(); i++)
    if(tasks_[i]->getPriority() < priority)
      tasks_[i]->changeState(Task::IDLE);
}


}  // namespace
