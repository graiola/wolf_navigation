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
  ,freq_(freq)
  ,nh_(nh)
  ,paused_running_task_(nullptr)
  ,admitted_task_(nullptr)
  ,admitted_revision_(0)
{
#ifdef RT_GUI
  rt_gui::RtGuiClient::getIstance().init("/wolf_rviz",nh_.getNamespace());
#endif
  task_loader_.reset(new pluginlib::ClassLoader<Task>("task_interface", "task_interface::Task"));
  controller_ = std::make_shared<wolf_navigation_utils::MoveBaseExecutionController>(nh_);
  // F3/REV-013: goal-equivalence tolerances are configurable per deployment
  // instead of the previous hardcoded 0.05/0.05 defaults; those same values
  // remain the defaults here so unconfigured launches are unaffected.
  double goal_xy_tolerance = 0.05;
  double goal_yaw_tolerance = 0.05;
  nh_.param("goal_xy_tolerance", goal_xy_tolerance, goal_xy_tolerance);
  nh_.param("goal_yaw_tolerance", goal_yaw_tolerance, goal_yaw_tolerance);
  controller_->setTolerances(goal_xy_tolerance, goal_yaw_tolerance);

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
  for(unsigned int i=0;i<tasks_.size();i++)
    tasks_[i].reset();
}

bool TaskManager::loadTask(const TaskInfo& task)
{
  std::lock_guard<std::mutex> lg(mtx_);

  try
  {
    ROS_INFO("[TaskManager] Loading plugin %s with name %s and priority %i",task.plugin_.c_str(),task.name_.c_str(),task.priority_);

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

  if(running_task_.get() && running_task_.get()->getTaskName() == task_name)
  {
    ROS_WARN("[TaskManager] Trying to unload a running task, abort");
    return true;
  }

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
    ROS_WARN("[TaskManager] Task %s does not exist!", task_name.c_str());
    return true;
  }

  return true;
}

void TaskManager::step(double dt)
{
  mtx_.lock();

  // Admit the running task's goal to the controller BEFORE terminal
  // evaluation. Admission version-stamps the terminal flags for the task that
  // owns the current execution, so a success/cancel result delivered for the
  // previous goal can never be consumed by the task that replaced it.
  Task* running = running_task_.get();
  if (running != nullptr)
  {
    const std::string phase = controller_->getPhase();
    const bool same_goal = controller_->isSameGoal(running->getGoal(), controller_->getCurrentGoal());
    if (admitted_task_ != running || !same_goal || phase == "Idle" ||
        (running->getState() == Task::RUNNING && phase == "Cancelled"))
    {
      controller_->sendGoal(running->getGoal(), running->getTaskName());
      admitted_task_ = running;
      admitted_revision_ = controller_->getGoalRevision();
    }
  }
  else if (admitted_task_ != nullptr)
  {
    // The admitted task ended: stop its execution exactly once, targeting the
    // revision that was admitted so a delayed stop cannot cancel a newer goal.
    controller_->cancelActive(0, admitted_revision_);
    admitted_task_ = nullptr;
    admitted_revision_ = 0;
  }

  // update all tasks (terminal evaluation)
  for(unsigned int i=0; i<tasks_.size(); i++)
    tasks_[i]->update(dt);

  // after update, clear the running task when no task is executing
  bool is_any_running = false;
  for(unsigned int i=0; i<tasks_.size(); i++)
    if (tasks_[i]->isExecuting())
      is_any_running = true;
  if (running_task_.get()!=nullptr && !is_any_running)
    running_task_.set(nullptr);

  mtx_.unlock();
}

void TaskManager::loop()
{
  double dt = 1.0/freq_;
  ros::Rate rate(freq_);

  while(ros::ok())
  {
    step(dt);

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
        running_task_.get()->changeState(Task::PAUSED);
        task->changeState(Task::RUNNING);
        running_task_.set(task);
        cancelAdmittedExecution();
      }
    }
    else
    {
      running_task_.set(task);
      running_task_.get()->changeState(Task::RUNNING);
    }
  }
}

void TaskManager::reset()
{
  controller_->reset();
  timer_ = 0.0;
  admitted_task_ = nullptr;
  admitted_revision_ = 0;
}

bool TaskManager::isGoalReached()
{
  return controller_->isGoalReached();
}

bool TaskManager::isGoalAborted()
{
  return controller_->isGoalAborted();
}

bool TaskManager::isGoalCancelled()
{
  return controller_->isGoalCancelled();
}

bool TaskManager::isGoalChanged()
{
  return controller_->isGoalChanged();
}

bool TaskManager::isRunning(const Task* task) const
{
  return running_task_.get() == task;
}

bool TaskManager::cancelRunningTask(Task* task)
{
  if (task == nullptr || running_task_.get() != task)
    return false;
  if (admitted_task_ == nullptr)
    return false;
  cancelAdmittedExecution();
  return true;
}

bool TaskManager::registerTask(const Task::Ptr& task, unsigned int priority, const std::string& task_name)
{
  if (!task)
    return false;
  std::lock_guard<std::mutex> lg(mtx_);
  for (const auto& t : tasks_)
    if (t->getTaskName() == task_name)
    {
      ROS_WARN("[TaskManager] Task %s already exists!", task_name.c_str());
      return false;
    }
  task->init(nh_, priority, this, task_name);
  tasks_.push_back(task);
  return true;
}

void TaskManager::cancelAdmittedExecution()
{
  if (admitted_task_ != nullptr)
    controller_->cancelActive(0, admitted_revision_);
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
  std::lock_guard<std::mutex> lg(mtx_);
  if(running_task_.get()!=nullptr)
  {
    paused_running_task_ = running_task_.get();
    running_task_.get()->changeState(Task::PAUSED);
    cancelAdmittedExecution();
  }
  else
    ROS_WARN("[TaskManager] Nothing to pause");
  return true;
}

bool TaskManager::resumeRunningTaskService(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res)
{
  std::lock_guard<std::mutex> lg(mtx_);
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
  std::lock_guard<std::mutex> lg(mtx_);
  for(unsigned int i=0; i<tasks_.size(); i++)
    tasks_[i]->changeState(Task::IDLE);
  controller_->reset();
  admitted_task_ = nullptr;
  admitted_revision_ = 0;
}

void TaskManager::resetLowerPriorityTasks(const unsigned int& priority)
{
  for(unsigned int i=0; i<tasks_.size(); i++)
    if(tasks_[i]->getPriority() < priority)
      tasks_[i]->changeState(Task::IDLE);
}

}  // namespace
