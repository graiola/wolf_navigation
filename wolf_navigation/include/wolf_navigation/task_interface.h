/*
 * Copyright (C) 2022 Gennaro Raiola
 * Author: Gennaro Raiola
 * email:  gennaro.raiola@gmail.com
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>
 *
*/

#ifndef WOLF_NAVIGATION_TASK_INTERFACE
#define WOLF_NAVIGATION_TASK_INTERFACE

/*#include <ros/ros.h>
#include <wolf_navigation/task.h>

namespace wolf_navigation {

class TaskInterface : public Task
{

public:

  const std::string CLASS_NAME = "TaskInterface";

  typedef std::shared_ptr<TaskInterface> Ptr;

  TaskInterface(Task::Ptr task);
  virtual ~TaskInterface();

  void start();

  void pause();

  void stop();



protected:

  virtual void update(double dt) override;

  virtual void onIdle() override;
  virtual void onPaused() override;
  virtual void onRunning() override;
  virtual void onFinished() override;

  Task::Ptr task_;

};

} // namespace
*/
#endif

