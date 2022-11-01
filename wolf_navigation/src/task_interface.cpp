#include "wolf_navigation/task_interface.h"
#ifdef RT_GUI
#include <rt_gui/rt_gui_client.h>
#endif


namespace wolf_navigation
{

TaskInterface::TaskInterface(Task::Ptr task)
  :task_(task)
{

  // create interface
  #ifdef RT_GUI
  if(rt_gui::RtGuiClient::getIstance().init("wolf_panel",task_->getTaskName()))
  {
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(task_->getTaskName()),std::string("Start"), boost::bind(&TaskInterface::start,this)  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(task_->getTaskName()),std::string("Pause"), boost::bind(&TaskInterface::pause,this)  );
    rt_gui::RtGuiClient::getIstance().addTrigger(std::string(task_->getTaskName()),std::string("Stop"),  boost::bind(&TaskInterface::stop ,this)  );
  }
  #endif

}

TaskInterface::~TaskInterface()
{

}

void TaskInterface::start()
{
  task_->setTrigger(Task::RUNNING);
}

void TaskInterface::pause()
{
  task_->setTrigger(Task::PAUSED);
}

void TaskInterface::stop()
{
  task_->setTrigger(Task::IDLE);
}

void TaskInterface::update(double dt)
{
  task_->update(dt);
}

void TaskInterface::onIdle()
{
  task_->onIdle();
}

void TaskInterface::onPaused()
{
  task_->onPaused();
}

void TaskInterface::onRunning()
{
  task_->onRunning();
}

void TaskInterface::onFinished()
{
  task_->onFinished();
}

}  // namespace
