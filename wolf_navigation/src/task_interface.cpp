#include "wolf_navigation/task_interface.h"

namespace wolf_navigation
{

TaskInterface::TaskInterface(unsigned int priority)
{
  priority_ = priority;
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
