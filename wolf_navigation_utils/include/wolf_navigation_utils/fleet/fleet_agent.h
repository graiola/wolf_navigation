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

#ifndef WOLF_NAVIGATION_UTILS_FLEET_AGENT_H
#define WOLF_NAVIGATION_UTILS_FLEET_AGENT_H

// ROS
#include <ros/ros.h>
#include <interactive_markers/interactive_marker_server.h>
#include <interactive_markers/menu_handler.h>
#include <visualization_msgs/MarkerArray.h>
#include <urdf/model.h>
#include <srdfdom/model.h>
#include <tf2_eigen/tf2_eigen.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/ColorRGBA.h>
#include <nav_msgs/Path.h>

// WoLF
#include <wolf_navigation_utils/common/gps_map_converter.h>
#include <wolf_controller_utils/pose_getter.h>
#include <wolf_controller_utils/tools.h>

namespace wolf_navigation_utils
{

class FleetAgent
{

public:

  enum formation_t {LOOSE=0,COMPACT};
  enum int_marker_controls_t {TRANSLATION=0,ORIENTATION};

  typedef std::shared_ptr<FleetAgent> Ptr;

  FleetAgent(const std::string& agent_name);

  ~FleetAgent();

  bool init(ros::NodeHandle& nh, std::shared_ptr<interactive_markers::InteractiveMarkerServer>& server);

  const std::string& getTFPrefix();

  const std::string& getAgentName();

  const std::string& getBaseLinkName();

  GpsMapConverter* getGpsMapConverter() const;

  void goTo(const sensor_msgs::NavSatFix& gps);

  void goTo(const geometry_msgs::Pose& pose, bool send_gps_coord = false);

  void goTo(const Eigen::Affine3d& pose, bool send_gps_coord = false);

  void sendPath(const nav_msgs::Path& path);

  void setFormation(formation_t formation);

  formation_t getFormation();

  void setLooseFormation();

  void setCompactFormation();

  void setMarkerColor(const double& r, const double& g, const double& b);

 private:

  void createInteractiveMarkerMenu();
  visualization_msgs::InteractiveMarker createInteractiveMarker(const geometry_msgs::Pose& ref);
  visualization_msgs::MarkerArray createMarker(const geometry_msgs::Pose& ref);

  wolf_controller_utils::PoseGetter pose_getter_;

  urdf::Model urdf_model_;
  srdf::Model srdf_model_;
  std::vector<urdf::LinkSharedPtr> links_;

  std::string tf_prefix_;
  std::string agent_name_;
  std::string base_link_name_;

  GpsMapConverter::Ptr gps_map_converter_;

  interactive_markers::MenuHandler menu_handler_;
  interactive_markers::MenuHandler::EntryHandle loose_entry_;
  interactive_markers::MenuHandler::EntryHandle compact_entry_;
  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;
  std_msgs::ColorRGBA marker_color_;

  ros::Publisher goto_gps_pub_;
  ros::Publisher goto_pose_pub_;
  ros::Publisher path_pub_;

  formation_t formation_;
};

} // namespace

#endif
