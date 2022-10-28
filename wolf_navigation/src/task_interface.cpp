#include "wolf_navigation/task_interface.h"

namespace wolf_navigation
{

TaskInterface::TaskInterface(unsigned int priority)
{
  priority_ = priority;
  state_ = trigger_ = IDLE;
}

TaskInterface::~TaskInterface()
{

}

void TaskInterface::update(double dt)
{
  switch (state_)
  {
  case IDLE:
    onIdle();

    if(trigger_ == RUNNING)
      state_ = RUNNING;

    break;

  case RUNNING:
    onRunning();

    if(trigger_ == PAUSED)
      state_ = PAUSED;
    else if(trigger_ == FINISHED)
      state_ = FINISHED;

    break;

  case PAUSED:
    onPaused();

    if(trigger_ == IDLE)
      state_ = IDLE;
    else if(trigger_ == RUNNING)
      state_ = RUNNING;

    break;

  case FINISHED:
    onFinished();

    if(trigger_ == IDLE)
      state_ = IDLE;

    break;
  };
}

TaskInterface::state_t TaskInterface::getState()
{
  return state_;
}

unsigned int TaskInterface::getPriority()
{
  return priority_;
}


}  // namespace
