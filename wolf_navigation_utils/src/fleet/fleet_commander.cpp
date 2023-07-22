#include "wolf_navigation_utils/fleet/fleet_commander.h"

#include <wolf_controller_utils/converters.h>
#include <wolf_navigation_utils/common/common.h>

using namespace wolf_navigation_utils;
using namespace wolf_controller_utils;


FleetCommander::FleetCommander()
{
  interactive_marker_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>("fleet_commander");
}

FleetCommander::~FleetCommander()
{
}

void FleetCommander::init(ros::NodeHandle& nh)
{
  nh_ = nh;

  // Add ROS services, publishers and subscribers
  register_srv_    = nh_.advertiseService("register_agent",    &FleetCommander::registerAgentCB,   this);
  unregister_srv_  = nh_.advertiseService("unregister_agent",  &FleetCommander::unregisterAgentCB, this);

  pose_sub_ = nh_.subscribe("goto_pose", 1, &FleetCommander::poseCallback, this);
  gps_sub_  = nh_.subscribe("goto_gps",  1, &FleetCommander::gpsCallback,  this);

}

void FleetCommander::poseCallback(const geometry_msgs::PoseStamped& ref)
{
  unsigned int idx = 0;

  Eigen::Affine3d ref_T_leader, utm_T_ref, map_T_utm, map_T_leader, map_T_wingman, leader_T_wingman;

  utm_T_ref = pose_getter_.getAffine3d(UTM_FRAME,ref.header.frame_id);

  tf2::convert(ref.pose,ref_T_leader);

  std::lock_guard<std::mutex> lg(mtx_);

  // Fleet management
  if(agents_.size())
  {

    for (auto& agent : agents_)
    {

      map_T_utm = pose_getter_.getAffine3d(agent->getTFPrefix()+MAP_FRAME,UTM_FRAME);

      if(idx==0) // Leader
      {
        map_T_leader = map_T_utm * utm_T_ref * ref_T_leader;
        agent->goTo(map_T_leader);
      }
      else // Wingman
      {
        leader_T_wingman = relative_poses_[idx];
        map_T_wingman = map_T_utm * utm_T_ref * ref_T_leader * leader_T_wingman;
        agent->goTo(map_T_wingman);
      }

      idx++;
    }
  }
  else
    ROS_WARN("[FleetCommander] there are no agents in the fleet, have you registered any?");
}

void FleetCommander::gpsCallback(const sensor_msgs::NavSatFix& gps)
{
  std::lock_guard<std::mutex> lg(mtx_);
  // TODO
}

bool FleetCommander::registerAgentCB(wolf_msgs::stringRequest &req, wolf_msgs::stringResponse &res)
{
  std::lock_guard<std::mutex> lg(mtx_);
  res.success = true;
  for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); it++)
  {
    if(it->get()->getAgentName() == req.data)
    {
      ROS_WARN("[FleetCommander] %s is already registered in the fleet",req.data.c_str());
      res.success = false;
      break;
    }
  }
  if(res.success == true)
  {
    FleetAgent::Ptr new_agent = std::make_shared<FleetAgent>(req.data);
    if(new_agent->init(nh_,interactive_marker_server_))
    {
      agents_.push_back(new_agent);
      updateAgentRelativePoses();

      // FIXME no mutex in the callback!
      interactive_marker_server_->setCallback(new_agent->getAgentName(),boost::bind(&FleetCommander::updateAgentRelativePoses,this));

      ROS_INFO("[FleetCommander] %s has been successfully registered in the fleet",req.data.c_str());
    }
    else
      res.success = false;
  }
  return res.success;
}

bool FleetCommander::unregisterAgentCB(wolf_msgs::stringRequest &req, wolf_msgs::stringResponse &res)
{
  std::lock_guard<std::mutex> lg(mtx_);
  unsigned int initial_size = agents_.size();
  for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); )
  {
    if(it->get()->getAgentName() == req.data)
      it =  agents_.erase(it);
    else
      it++;
  }

  if(agents_.size() == initial_size)
  {
    res.success = false;
    ROS_WARN("[FleetCommander] %s is not part of the fleet",req.data.c_str());
  }
  else
  {
    res.success = true;
    updateAgentRelativePoses();
    ROS_INFO("[FleetCommander] %s has been successfully removed from the fleet",req.data.c_str());
  }
  return res.success;
}

void FleetCommander::updateAgentRelativePoses()
{
  relative_poses_.clear();
  visualization_msgs::InteractiveMarker int_marker;
  Eigen::Affine3d map_T_map, map_T_leader, map_T_wingman, leader_T_wingman;
  for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); it++)
  {
    auto current_agent = it->get();
    auto leader_agent = agents_.begin()->get();

    if(interactive_marker_server_->get(current_agent->getAgentName(),int_marker))
    {
      if(it == agents_.begin()) // Leader
      {
        tf2::convert(int_marker.pose,map_T_leader);
        relative_poses_.push_back(Eigen::Affine3d::Identity());
      }
      else // Wingman
      {
        map_T_map = pose_getter_.getAffine3d(leader_agent->getTFPrefix()+MAP_FRAME,current_agent->getTFPrefix()+MAP_FRAME);
        tf2::convert(int_marker.pose,map_T_wingman);
        leader_T_wingman = map_T_leader.inverse() * map_T_map * map_T_wingman;
        relative_poses_.push_back(leader_T_wingman);
      }
    }
  }

}

