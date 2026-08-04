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

#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H


#include <task_interface/task_interface.h>
#include <wolf_msgs/TaskInfo.h>
#include <wolf_msgs/TaskName.h>

// STD
#include <mutex>
#include <memory>
#include <string>
#include <vector>

// ROS
#include <ros/ros.h>
#include <std_srvs/Empty.h>
#include <pluginlib/class_loader.h>

// WoLF
#include <wolf_controller_utils/tools.h>
#include <wolf_navigation_utils/move_base_execution_controller.h>

namespace task_interface {

class TaskManager
{

public:

  struct TaskInfo
  {

  public:

    TaskInfo(std::string plugin, std::string name, unsigned int priority)
    {
      plugin_ = plugin;
      name_ = name;
      priority_ = priority;
    }

    std::string plugin_;
    std::string name_;
    unsigned int priority_;

  };

  struct RunningTask // Monitor for the running task
  {
    public:

      void set(Task* task) {std::lock_guard<std::mutex> lg(mtx_); task_ = task;}
      Task* get() {std::lock_guard<std::mutex> lg(mtx_); return task_;}
      Task* get() const {std::lock_guard<std::mutex> lg(mtx_); return task_;}

    private:

      Task* task_ = nullptr;
      mutable std::mutex mtx_;
  };

  typedef std::shared_ptr<TaskManager> Ptr;

  TaskManager(const ros::NodeHandle& nh, const double& freq = 10.0);
  TaskManager(const ros::NodeHandle& nh, const std::vector<TaskInfo>& tasks, const double& freq = 10.0);
  ~TaskManager();

  void loop();

  // One manager iteration: admits the running task's goal to the controller
  // before terminal evaluation, updates all tasks, and clears the running task
  // when no task is executing. `loop()` calls this repeatedly.
  void step(double dt);

  void requestToRun(Task *task);

  bool isGoalReached();

  bool isGoalAborted();

  bool isGoalCancelled();

  bool isGoalChanged();

  // True when `task` is the currently running task.
  bool isRunning(const Task* task) const;

  // Cancel the execution admitted for `task` (if it is the running task).
  // Returns true when a backend cancel was actually issued.
  bool cancelRunningTask(Task* task);

  // Register a pre-constructed task without pluginlib (used by tests and
  // embedded deployments). `init()` is called on the task. Fails if a task
  // with the same name is already registered.
  bool registerTask(const Task::Ptr& task, unsigned int priority, const std::string& task_name);

  wolf_navigation_utils::MoveBaseExecutionController::Ptr getController() { return controller_; }

  bool loadTaskService(wolf_msgs::TaskInfo::Request& req,
                       wolf_msgs::TaskInfo::Response& res);

  bool unloadTaskService(wolf_msgs::TaskName::Request& req,
                         wolf_msgs::TaskName::Response& res);

  bool pauseRunningTaskService(std_srvs::Empty::Request& req,
                               std_srvs::Empty::Response& res);

  bool resumeRunningTaskService(std_srvs::Empty::Request& req,
                               std_srvs::Empty::Response& res);

  void resetAllTasks();

  void resetLowerPriorityTasks(const unsigned int& priority);

protected:

  void reset();

private:

  bool loadTask(const TaskInfo& task);

  bool unloadTask(const std::string& task_name);

  // Cancel the execution currently admitted to the controller, if any.
  void cancelAdmittedExecution();

  std::vector<Task::Ptr> tasks_;
  RunningTask running_task_;
  Task* paused_running_task_;
  wolf_navigation_utils::MoveBaseExecutionController::Ptr controller_;

  // The task whose goal is currently admitted to the controller and the goal
  // revision that admission produced. Used to admit the pending goal before
  // terminal evaluation and to target cancels at the correct execution.
  Task* admitted_task_;
  uint64_t admitted_revision_;

  double prev_distance_;

  double timer_;

  std::shared_ptr<pluginlib::ClassLoader<Task> > task_loader_;

  double freq_;

  ros::ServiceServer load_task_;
  ros::ServiceServer unload_task_;
  ros::ServiceServer resume_running_task_;
  ros::ServiceServer pause_running_task_;

  std::mutex mtx_;

  ros::NodeHandle nh_;

};

} // namespace

#endif
