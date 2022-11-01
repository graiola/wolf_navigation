#include "wolf_navigation/task_waypoints_interface.h"
#ifdef RT_GUI
#include <rt_gui/rt_gui_client.h>
#endif


namespace wolf_navigation
{

TaskWaypointsInterface::TaskWaypointsInterface(TaskWaypoints::Ptr task)
  :TaskInterface(task)
{
  // create interface
  #ifdef RT_GUI
  rt_gui::RtGuiClient::getIstance().addBool(std::string(task_->getTaskName()),std::string("Patrol mode"),&patrol_mode_);
  #endif

}

}  // namespace
