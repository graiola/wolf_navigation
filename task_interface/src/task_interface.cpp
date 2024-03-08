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

  start_ = nh_.advertiseService("start", &Task::start ,this);
  pause_ = nh_.advertiseService("pause", &Task::pause ,this);
  reset_ = nh_.advertiseService("reset", &Task::reset ,this);
  stop_  = nh_.advertiseService("stop",  &Task::stop  ,this);

  status_pub_  = nh_.advertise<std_msgs::String>("status", 10);
}

Task::~Task()
{
  #ifdef RT_GUI
  if(spawn_interface_)
    rt_gui::RtGuiClient::getIstance().remove(getTaskName());
  #endif
}

void Task::start()
{
  setTrigger(Task::RUNNING);
}

void Task::pause()
{
  setTrigger(Task::PAUSED);
}

void Task::reset()
{
  setTrigger(Task::IDLE);
}

void Task::stop()
{
  setTrigger(Task::FINISHED);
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

bool Task::start(std_srvs::Empty::Request &/*req*/, std_srvs::Empty::Response &/*res*/)
{
  start();
  return true;
}

bool Task::pause(std_srvs::Empty::Request &/*req*/, std_srvs::Empty::Response &/*res*/)
{
  pause();
  return true;
}

bool Task::reset(std_srvs::Empty::Request &/*req*/, std_srvs::Empty::Response &/*res*/)
{
  reset();
  return true;
}

bool Task::stop(std_srvs::Empty::Request &/*req*/, std_srvs::Empty::Response &/*res*/)
{
  stop();
  return true;
}

}  // namespace
