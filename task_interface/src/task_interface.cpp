#include "task_interface/task_interface.h"
#include "task_interface/task_manager.h"

namespace task_interface
{

#define MAP_FRAME "map"

std::string enumToString(const Task::state_t& state)
{
  std::string ret = "Idle";
  switch (state)
  {

  case Task::state_t::NONE:
    ret = "None";
    break;

  case Task::state_t::IDLE:
    ret = "Idle";
    break;

  case Task::state_t::RUNNING:
    ret = "Running";
    break;

  case Task::state_t::PAUSED:
    ret = "Paused";
    break;

  case Task::state_t::FINISHED:
    ret = "Finished";
    break;

  case Task::state_t::STOPPING:
    ret = "Stopping";
    break;
  };

  return ret;
}

void Task::init(const ros::NodeHandle& nh, unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{
  priority_ = priority;
  state_ = prev_state_ = trigger_ = IDLE;
  status_ = enumToString(state_);
  task_manager_ = task_manager;
  task_name_ = task_name;
  entry_executed_ = false;
  nh_ = ros::NodeHandle(nh.getNamespace()+"/"+task_name);

  nh_.param("task_gui", spawn_interface_, false);

  robot_base_frame_ = "base_link";
  nh_.getParam("robot_base_frame", robot_base_frame_);

  std::string tf_prefix = "";
  nh_.getParam("tf_prefix", tf_prefix);
  wolf_controller_utils::fixTFprefix(tf_prefix);
  tf_prefix_ = tf_prefix;

  tf_buffer_   = std::make_unique<tf2_ros::Buffer>();
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  // create interface
  #ifdef RT_GUI
  if(spawn_interface_)
  {
    rt_gui::RtGuiClient::getIstance().addLabel(std::string(getTaskName()),  std::string("Status"),  &status_  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(getTaskName()),std::string("Start"),   boost::bind(&Task::start ,this)  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(getTaskName()),std::string("Pause"),   boost::bind(&Task::pause ,this)  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(getTaskName()),std::string("Reset"),   boost::bind(&Task::reset ,this)  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(getTaskName()),std::string("Stop"),    boost::bind(&Task::stop  ,this)  );
  }
  #endif

  start_task_ = nh_.advertiseService("start_task", &Task::startTask, this);
  pause_task_ = nh_.advertiseService("pause_task", &Task::pauseTask, this);
  reset_task_ = nh_.advertiseService("reset_task", &Task::resetTask, this);
  stop_task_  = nh_.advertiseService("stop_task",  &Task::stopTask,  this);

  status_pub_  = nh_.advertise<std_msgs::String>("status", 10);
}

Task::~Task()
{
  #ifdef RT_GUI
  if(spawn_interface_)
    rt_gui::RtGuiClient::getIstance().remove(getTaskName());
  #endif
}

bool Task::canStart(std::string& /*reason*/) const
{
  return true;
}

bool Task::canPause(std::string& reason) const
{
  if (state_ == RUNNING)
    return true;

  if (state_ == PAUSED)
  {
    reason = "Task is already paused";
    return true;
  }

  reason = "Task is not running";
  return false;
}

bool Task::canReset(std::string& /*reason*/) const
{
  return true;
}

bool Task::canStop(std::string& /*reason*/) const
{
  return true;
}

void Task::onStartCommand()
{
}

void Task::onPauseCommand()
{
}

void Task::onResetCommand()
{
}

void Task::onStopCommand()
{
}

bool Task::isExecuting() const
{
  return state_ == RUNNING || state_ == STOPPING;
}

void Task::onStopping()
{
  // Wait for the backend terminal acknowledgement of the admitted execution
  // before finishing. The controller version-stamps these flags, so a result
  // belonging to a different goal revision is never consumed here.
  if (task_manager_ &&
      (task_manager_->isGoalCancelled() ||
       task_manager_->isGoalReached() ||
       task_manager_->isGoalAborted()))
  {
    setTrigger(FINISHED);
  }
}

void Task::entryStopping()
{
}

bool Task::startTask(std::string& message)
{
  std::string reason;
  if (!canStart(reason))
  {
    message = reason.empty() ? "Task rejected start" : reason;
    ROS_WARN_STREAM("[" << getTaskName() << "] Start rejected: " << message);
    return false;
  }

  onStartCommand();
  setTrigger(Task::RUNNING);
  message = "Start accepted";
  return true;
}

bool Task::pauseTask(std::string& message)
{
  if (state_ == PAUSED)
  {
    message = "Task is already paused";
    return true;
  }

  std::string reason;
  if (!canPause(reason))
  {
    message = reason.empty() ? "Task rejected pause" : reason;
    ROS_WARN_STREAM("[" << getTaskName() << "] Pause rejected: " << message);
    return false;
  }

  onPauseCommand();
  setTrigger(Task::PAUSED);
  message = "Pause accepted";
  return true;
}

bool Task::resetTask(std::string& message)
{
  std::string reason;
  if (!canReset(reason))
  {
    message = reason.empty() ? "Task rejected reset" : reason;
    ROS_WARN_STREAM("[" << getTaskName() << "] Reset rejected: " << message);
    return false;
  }

  onResetCommand();
  if (task_manager_ && task_manager_->getController())
  {
    task_manager_->getController()->reset();
  }
  setTrigger(Task::IDLE);
  message = "Reset accepted";
  return true;
}

bool Task::stopTask(std::string& message)
{
  if (state_ == IDLE || state_ == FINISHED)
  {
    message = "Task already stopped";
    return true;
  }

  std::string reason;
  if (!canStop(reason))
  {
    message = reason.empty() ? "Task rejected stop" : reason;
    ROS_WARN_STREAM("[" << getTaskName() << "] Stop rejected: " << message);
    return false;
  }

  onStopCommand();

  if (task_manager_ && task_manager_->isRunning(this))
  {
    // The executing task must not report finished before the backend has
    // acknowledged the terminal outcome of the stop: transition to STOPPING
    // and let onStopping() consume the versioned terminal flag.
    changeState(STOPPING);
    entry_executed_ = false;
    if (!task_manager_->cancelRunningTask(this))
      setTrigger(FINISHED);
  }
  else
  {
    // Not executing: there is no backend execution to stop or to wait for.
    setTrigger(FINISHED);
  }
  message = "Stop accepted";
  return true;
}

void Task::start()
{
  std::string message;
  startTask(message);
}

void Task::pause()
{
  std::string message;
  pauseTask(message);
}

void Task::reset()
{
  std::string message;
  resetTask(message);
}

void Task::stop()
{
  std::string message;
  stopTask(message);
}

void Task::update(double dt)
{

  dt_ = dt;

  switch (state_)
  {

  case NONE:
    break;

  case IDLE:

    if(!entry_executed_)
    {
      entryIdle();
      entry_executed_ = true;
    }

    onIdle();

    if(trigger_ == RUNNING)
      requestToRun();

    break;

  case RUNNING:

    if(!entry_executed_)
    {
      entryRunning();
      entry_executed_ = true;
    }

    onRunning();
    if(trigger_ == PAUSED)
      state_ = PAUSED;
    else if(trigger_ == FINISHED)
      state_ = FINISHED;
    else if(trigger_ == IDLE)
      state_ = IDLE;

    break;

  case PAUSED:

    if(!entry_executed_)
    {
      entryPaused();
      entry_executed_ = true;
    }

    onPaused();

    if(trigger_ == IDLE)
      state_ = IDLE;
    else if(trigger_ == RUNNING)
      requestToRun();

    break;

  case FINISHED:

    if(!entry_executed_)
    {
      entryFinished();
      entry_executed_ = true;
    }

    onFinished();

    if(trigger_ == IDLE)
      state_ = IDLE;
    else if(trigger_ == RUNNING)
      requestToRun();

    break;

  case STOPPING:

    if(!entry_executed_)
    {
      entryStopping();
      entry_executed_ = true;
    }

    onStopping();

    if(trigger_ == FINISHED)
      state_ = FINISHED;
    else if(trigger_ == IDLE)
      state_ = IDLE;

    break;
  };

  if(prev_state_ != state_) // state changed
  {
    entry_executed_ = false;
    // cleanup the trigger when state changed
    //trigger_ = NONE;
  }

  trigger_ = NONE;

  prev_state_ = state_;

  status_ = enumToString(state_);

  status_msg_.data = status_;
  status_pub_.publish(status_msg_);
}

void Task::changeState(state_t state)
{
  state_ = state;
}

void Task::setTrigger(state_t trigger)
{
  trigger_ = trigger;
}

Task::state_t Task::getState() const
{
  return state_;
}

unsigned int Task::getPriority() const
{
  return priority_;
}

const std::string &Task::getTaskName()
{
  return task_name_;
}

const move_base_msgs::MoveBaseGoal &Task::getGoal()
{
  return goal_;
}

const double &Task::getPauseTime()
{
  return pause_time_;
}

geometry_msgs::TransformStamped Task::getRobotPose()
{
  geometry_msgs::TransformStamped map_T_robot = geometry_msgs::TransformStamped();
  try
  {
    map_T_robot = tf_buffer_->lookupTransform(tf_prefix_+MAP_FRAME, tf_prefix_+robot_base_frame_, ros::Time(0), ros::Duration(2.0));
  }
  catch (tf2::TransformException &ex)
  {
    ROS_ERROR("[TaskInterface] %s",ex.what());
  }
  return map_T_robot;
}

void Task::requestToRun()
{
  task_manager_->requestToRun(this);
}

bool Task::startTask(std_srvs::Trigger::Request &/*req*/, std_srvs::Trigger::Response &res)
{
  res.success = startTask(res.message);
  return true;
}

bool Task::pauseTask(std_srvs::Trigger::Request &/*req*/, std_srvs::Trigger::Response &res)
{
  res.success = pauseTask(res.message);
  return true;
}

bool Task::resetTask(std_srvs::Trigger::Request &/*req*/, std_srvs::Trigger::Response &res)
{
  res.success = resetTask(res.message);
  return true;
}

bool Task::stopTask(std_srvs::Trigger::Request &/*req*/, std_srvs::Trigger::Response &res)
{
  res.success = stopTask(res.message);
  return true;
}

}  // namespace
