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

#ifndef WOLF_NAVIGATION_UTILS_FLEET_COMMANDER_H
#define WOLF_NAVIGATION_UTILS_FLEET_COMMANDER_H

// ROS
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf2_ros/transform_listener.h>

// WoLF
#include <wolf_navigation_utils/fleet/fleet_agent.h>
#include <wolf_msgs/string.h>
#include <wolf_controller_utils/tools.h>
#include <wolf_controller_utils/pose_getter.h>

// STD
#include <memory>
#include <mutex>

namespace wolf_navigation_utils
{

class FleetCommander
{

public:

  typedef std::shared_ptr<FleetCommander> Ptr;
  typedef std::list<FleetAgent::Ptr> agents_list_t;

  FleetCommander();
  ~FleetCommander();

  void init(ros::NodeHandle &nh);

private:

  void poseCallback(const geometry_msgs::PoseStamped& ref);

  void gpsCallback(const sensor_msgs::NavSatFix& gps);

  bool registerAgentCB(wolf_msgs::stringRequest& req, wolf_msgs::stringResponse& res);

  bool unregisterAgentCB(wolf_msgs::stringRequest& req, wolf_msgs::stringResponse& res);

  void setLooseFormation();

  void setCompactFormation();

  void updateAgentRelativePoses();

  void defineLeader();

  wolf_controller_utils::PoseGetter pose_getter_;

  agents_list_t agents_;
  std::vector<Eigen::Affine3d> relative_poses_;
  FleetAgent* leader_;

  ros::NodeHandle nh_;

  ros::Subscriber pose_sub_;
  ros::Subscriber gps_sub_;

  ros::ServiceServer register_srv_;
  ros::ServiceServer unregister_srv_;

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;

  std::mutex mtx_;

};

} // namespace

#endif
