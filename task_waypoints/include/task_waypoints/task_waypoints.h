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

#include <pluginlib/class_list_macros.h>
#include <tf2_ros/transform_listener.h>

#include <task_waypoints/AddWaypoint.h>
#include <task_waypoints/AddWaypoints.h>

namespace task_waypoints {

class TaskWaypoints : public task_interface::Task
{

public:

  typedef std::shared_ptr<TaskWaypoints> Ptr;

  TaskWaypoints();
  virtual ~TaskWaypoints() override;

  virtual void init(const ros::NodeHandle& nh, unsigned int priority, task_interface::TaskManager* task_manager, const std::string& task_name = "task_waypoints") override;

  bool addWaypointCB(task_waypoints::AddWaypointRequest& req, task_waypoints::AddWaypointResponse& res);
  bool addWaypointsCB(task_waypoints::AddWaypointsRequest& req, task_waypoints::AddWaypointsResponse& res);

protected:

  virtual void onIdle() override;
  virtual void onPaused() override;
  virtual void onRunning() override;
  virtual void onFinished() override;

  virtual void entryIdle() override;
  virtual void entryPaused() override;
  virtual void entryRunning() override;
  virtual void entryFinished() override;

private:

  void mapToGps(const geometry_msgs::Pose& map_T_waypoint, double& latitude, double& longitude, double& yaw);
  void gpsToMap(const double& latitude, const double& longitude, const double& yaw, geometry_msgs::Pose& map_T_waypoint);

  void addWaypoint(const double& x, const double& y, const double& yaw = 0.0, const bool& global = false, const double& pause_time = 0.0);
  void addWaypoint();
  void saveWaypoints();
  void loadWaypoints();

  Waypoints::Ptr waypoints_;

  bool patrol_mode_;
  bool gps_enabled_;

  std::string waypoints_file_;

  std::string utm_zone_;
  std::string robot_base_frame_;
  std::string tf_prefix_;

  ros::ServiceServer add_waypoint_;
  ros::ServiceServer add_waypoints_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

};

} // namespace

PLUGINLIB_EXPORT_CLASS(task_waypoints::TaskWaypoints, task_interface::Task)

#endif

