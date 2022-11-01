#include "wolf_navigation/task.h"
#include "wolf_navigation/move_base_planner.h"

namespace wolf_navigation
{

Task::Task(unsigned int priority, MoveBasePlanner* move_base_planner, const std::string &task_name)
{
  priority_ = priority;
  state_ = trigger_ = IDLE;
  move_base_planner_ = move_base_planner;
  task_name_ = task_name;

  // create interface
  #ifdef RT_GUI
  if(rt_gui::RtGuiClient::getIstance().isInitialized())
  {
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(getTaskName()),std::string("Start"), boost::bind(&Task::start,this)  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(getTaskName()),std::string("Pause"), boost::bind(&Task::pause,this)  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(getTaskName()),std::string("Stop"),  boost::bind(&Task::stop ,this)  );
  }
  #endif
}

Task::~Task()
{

}

void Task::start()
{
  setTrigger(Task::RUNNING);
}

void Task::pause()
{
  setTrigger(Task::PAUSED);
}

void Task::stop()
{
  setTrigger(Task::IDLE);
}

void Task::update(double dt)
{
  switch (state_)
  {
  case IDLE:
    onIdle();

    if(trigger_ == RUNNING)
      requestToRun();

    break;

  case RUNNING:

    onRunning();
    if(trigger_ == PAUSED)
      state_ = PAUSED;
    else if(trigger_ == FINISHED)
      state_ = FINISHED;
    else if(trigger_ == IDLE)
      state_ = IDLE;

    break;

  case PAUSED:
    onPaused();

    if(trigger_ == IDLE)
      state_ = IDLE;
    else if(trigger_ == RUNNING)
      requestToRun();

    break;

  case FINISHED:
    onFinished();

    if(trigger_ == IDLE)
      state_ = IDLE;

    break;
  };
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

void Task::requestToRun()
{
  move_base_planner_->requestToRun(this);
}


}  // namespace
