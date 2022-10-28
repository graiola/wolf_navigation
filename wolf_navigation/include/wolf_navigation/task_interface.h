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

#include <ros/ros.h>

#include <mutex>
#include <memory>
#include <string>
#include <vector>

namespace wolf_navigation {

class TaskInterface
{

public:

  enum state_t {IDLE=0,RUNNING,PAUSED,FINISHED};

  const std::string CLASS_NAME = "TaskInterface";

  typedef std::shared_ptr<TaskInterface> Ptr;

  TaskInterface(unsigned int priority);
  virtual ~TaskInterface();

  virtual void update(double dt);

  state_t getState();
  unsigned int getPriority();


protected:

  virtual void onIdle() = 0;
  virtual void onPaused() = 0;
  virtual void onRunning() = 0;
  virtual void onFinished() = 0;

  state_t state_;
  state_t trigger_;
  unsigned int priority_;

};

} // namespace

#endif

