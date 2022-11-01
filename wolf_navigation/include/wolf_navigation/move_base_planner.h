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

#ifndef WOLF_NAVIGATION_MOVE_BASE_PLANNER
#define WOLF_NAVIGATION_MOVE_BASE_PLANNER

#include <ros/ros.h>
#include <wolf_navigation/task.h>

#include <mutex>
#include <memory>
#include <string>
#include <vector>

namespace wolf_navigation {

class MoveBasePlanner
{

public:

  struct RunningTask // Monitor for the running task
  {
    public:

      void set(Task* task) {std::lock_guard<std::mutex> lg(mtx_); task_ = task;}
      Task* get() {std::lock_guard<std::mutex> lg(mtx_); return task_;}

    private:

      Task* task_ = nullptr;
      std::mutex mtx_;
  };

  const std::string CLASS_NAME = "MoveBasePlanner";

  typedef std::shared_ptr<MoveBasePlanner> Ptr;

  MoveBasePlanner();
  ~MoveBasePlanner();

  void loop();

  void requestToRun(Task *task);

private:

  std::vector<Task::Ptr> tasks_;
  RunningTask running_task_;

};

} // namespace

#endif

