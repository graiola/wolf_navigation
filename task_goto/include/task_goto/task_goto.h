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

#ifndef TASK_GOTO
#define TASK_GOTO

#include <task_interface/task_interface.h>
#include <wolf_navigation_utils/common/gps_map_converter.h>
#include <wolf_msgs/Float32.h>
#include <wolf_msgs/SetPoseStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <pluginlib/class_list_macros.h>

namespace task_goto {

class TaskGoto : public task_interface::Task
{

public:

  typedef boost::shared_ptr<TaskGoto> Ptr;

  TaskGoto() {}
  virtual ~TaskGoto() override;

  virtual void init(const ros::NodeHandle& nh, unsigned int priority, task_interface::TaskManager* task_manager, const std::string& task_name = "task_goto") override;

protected:

  virtual void onIdle() override;
  virtual void onPaused() override;
  virtual void onRunning() override;
  virtual void onFinished() override;

  virtual void entryIdle() override;
  virtual void entryPaused() override;
  virtual void entryRunning() override;
  virtual void entryFinished() override;

  virtual bool canStart(std::string& reason) const override;
  virtual void onResetCommand() override;

private:

  bool setAcceptanceRadius(double radius);

  bool setAcceptanceRadiusCB(wolf_msgs::Float32Request& req, wolf_msgs::Float32Response& res);
  bool setGoalCB(wolf_msgs::SetPoseStampedRequest& req, wolf_msgs::SetPoseStampedResponse& res);

  bool checkAcceptanceRadius(const geometry_msgs::Pose& pose);
  bool hasValidPose(const geometry_msgs::PoseStamped& pose, std::string& reason) const;
  bool setGoal(const geometry_msgs::PoseStamped& pose, std::string& reason, bool autostart);

  void poseCallback(const geometry_msgs::PoseStamped& pose);
  void gpsCallback(const sensor_msgs::NavSatFix& gps);

  ros::Subscriber pose_sub_;
  ros::Subscriber gps_sub_;

  ros::ServiceServer set_acceptance_radius_srv_;
  ros::ServiceServer set_goal_srv_;

  wolf_navigation_utils::GpsMapConverter::Ptr gps_map_converter_;

  std::atomic<double> acceptance_radius_;
  bool autostart_on_goal_;
  bool goal_available_;

};

} // namespace

PLUGINLIB_EXPORT_CLASS(task_goto::TaskGoto, task_interface::Task)

#endif
