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

#ifndef TASK_INTERFACE_H
#define TASK_INTERFACE_H

// STD
#include <mutex>
#include <memory>
#include <string>
#include <vector>

// ROS
#include <ros/ros.h>
#include <move_base_msgs/MoveBaseGoal.h>
#include <std_srvs/Trigger.h>
#include <std_msgs/String.h>
#include <tf2_ros/transform_listener.h>

// WoLF
#include <wolf_navigation_utils/common/common.h>

#ifdef RT_GUI
#include <rt_gui_ros/rt_gui_client.h>
#endif

namespace task_interface {

class TaskManager;

class Task
{

public:

  friend TaskManager;

  enum state_t {NONE=0,IDLE,RUNNING,PAUSED,FINISHED,STOPPING};

  typedef boost::shared_ptr<Task> Ptr;

  Task() {}
  virtual ~Task();

  virtual void init(const ros::NodeHandle& nh, unsigned int priority, TaskManager* task_manager, const std::string& task_name = "task");

  void setTrigger(state_t trigger);

  state_t getState() const;

  unsigned int getPriority() const;

  void start();

  void pause();

  void reset();

  void stop();

  bool startTask(std::string& message);

  bool pauseTask(std::string& message);

  bool resetTask(std::string& message);

  bool stopTask(std::string& message);

  const std::string& getTaskName();

  const move_base_msgs::MoveBaseGoal& getGoal();

  const double& getPauseTime();

  geometry_msgs::TransformStamped getRobotPose();

  virtual void onIdle() = 0;
  virtual void onPaused() = 0;
  virtual void onRunning() = 0;
  virtual void onFinished() = 0;
  virtual void onStopping();

  virtual void entryIdle() = 0;
  virtual void entryPaused() = 0;
  virtual void entryRunning() = 0;
  virtual void entryFinished() = 0;
  virtual void entryStopping();

  // True while the task owns the controller execution (RUNNING or waiting for
  // the backend terminal acknowledgement of a stop).
  bool isExecuting() const;

protected:

  virtual bool canStart(std::string& reason) const;

  virtual bool canPause(std::string& reason) const;

  virtual bool canReset(std::string& reason) const;

  virtual bool canStop(std::string& reason) const;

  virtual void onStartCommand();

  virtual void onPauseCommand();

  virtual void onResetCommand();

  virtual void onStopCommand();

protected:

  void update(double dt);
  void requestToRun();
  void changeState(state_t state);

  ros::NodeHandle nh_;
  double dt_;

  unsigned int priority_;
  std::string task_name_;
  std::atomic<state_t> trigger_;
  state_t state_;
  state_t prev_state_;
  TaskManager* task_manager_;

  move_base_msgs::MoveBaseGoal goal_;
  double pause_time_;
  std::string status_;
  std::string tf_prefix_;

  bool spawn_interface_;
  std::string robot_base_frame_;

  std_msgs::String status_msg_;
  ros::Publisher status_pub_;

protected:

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

private:

  bool entry_executed_;

  bool startTask(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);

  bool pauseTask(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);

  bool resetTask(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);

  bool stopTask(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);

  ros::ServiceServer start_task_;
  ros::ServiceServer pause_task_;
  ros::ServiceServer reset_task_;
  ros::ServiceServer stop_task_;


};

} // namespace

#endif

