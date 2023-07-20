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

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <wolf_navigation_utils/common/gps_map_converter.h>
#include <wolf_msgs/string.h>
#include <wolf_controller_utils/tools.h>

#include <memory>
#include <mutex>

namespace wolf_navigation_utils
{

class FleetCommander
{

public:

  struct FleetMember
  {
    FleetMember(const std::string& name)
      :name_(name)
      ,gps_map_converter_(nullptr)
    {
    }
    void init(ros::NodeHandle& nh)
    {
      std::string tf_prefix = name_;
      wolf_controller_utils::fixTFprefix(tf_prefix);
      std::string gps_topic;
      ros::param::get("/"+name_+"/wolf_navigation/goto/gps_topic", gps_topic);
      gps_map_converter_ = std::make_shared<GpsMapConverter>(nh);
      gps_map_converter_->init(tf_prefix,gps_topic);
    }
    std::string name_;
    GpsMapConverter::Ptr gps_map_converter_;
  };

  typedef std::shared_ptr<FleetCommander> Ptr;
  typedef std::list<FleetMember> members_list_t;

  FleetCommander();
  ~FleetCommander();

  void init(ros::NodeHandle &nh);

private:

  void poseCallback(const geometry_msgs::PoseStamped& pose);

  void gpsCallback(const sensor_msgs::NavSatFix& gps);

  bool registerMemberCB(wolf_msgs::stringRequest& req, wolf_msgs::stringResponse& res);

  bool unregisterMemberCB(wolf_msgs::stringRequest& req, wolf_msgs::stringResponse& res);

  members_list_t members_;

  ros::NodeHandle nh_;

  ros::Subscriber pose_sub_;
  ros::Subscriber gps_sub_;

  ros::ServiceServer register_srv_;
  ros::ServiceServer unregister_srv_;

  std::mutex mtx_;

};

} // namespace

#endif
