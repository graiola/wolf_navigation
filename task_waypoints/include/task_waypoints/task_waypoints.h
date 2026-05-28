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

#ifndef TASK_WAYPOINTS
#define TASK_WAYPOINTS

#include <task_interface/task_interface.h>

#include "task_waypoints/waypoints.h"

#include <wolf_msgs/AddWaypoint.h>
#include <wolf_msgs/AddWaypoints.h>
#include <std_srvs/SetBool.h>

#include <wolf_navigation_utils/common/gps_map_converter.h>

#include <pluginlib/class_list_macros.h>
#include <tf2_ros/transform_listener.h>

namespace task_waypoints {

class TaskWaypoints : public task_interface::Task
{

public:

  typedef std::shared_ptr<TaskWaypoints> Ptr;

  TaskWaypoints() {};
  virtual ~TaskWaypoints() override;

  virtual void init(const ros::NodeHandle& nh, unsigned int priority, task_interface::TaskManager* task_manager, const std::string& task_name = "task_waypoints") override;

  bool addWaypointCB(wolf_msgs::AddWaypointRequest& req, wolf_msgs::AddWaypointResponse& res);
  bool addWaypointsCB(wolf_msgs::AddWaypointsRequest& req, wolf_msgs::AddWaypointsResponse& res);
  bool appendWaypointCB(wolf_msgs::AddWaypointRequest& req, wolf_msgs::AddWaypointResponse& res);
  bool appendWaypointsCB(wolf_msgs::AddWaypointsRequest& req, wolf_msgs::AddWaypointsResponse& res);
  bool setPatrolModeCB(std_srvs::SetBoolRequest& req, std_srvs::SetBoolResponse& res);

  void setPatrolMode(bool patrol);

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
  virtual void onStartCommand() override;
  virtual void onResetCommand() override;

private:

  void addWaypoint(const double& x, const double& y, const double& z, const double& yaw = 0.0, const bool& use_yaw = false, const bool& global = false, const double& pause_time = 0.0, const int &id = -1);
  void addWaypoint();
  void saveWaypoints();
  void loadWaypoints();
  void saveExploredMap(std::string mapname);
  void loadExploredMap(std::string mapname);

  Waypoints::Ptr waypoints_;
  wolf_navigation_utils::GpsMapConverter::Ptr gps_map_converter_;

  bool patrol_mode_;
  std::string maps_path_;

  std::string waypoints_file_;
  std::string robot_base_frame_;

  ros::ServiceServer add_waypoint_;
  ros::ServiceServer add_waypoints_;
  ros::ServiceServer append_waypoint_;
  ros::ServiceServer append_waypoints_;
  ros::ServiceServer set_patrol_mode_srv_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

};

} // namespace

PLUGINLIB_EXPORT_CLASS(task_waypoints::TaskWaypoints, task_interface::Task)

#endif
