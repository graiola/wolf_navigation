#include "wolf_navigation_utils/fleet/fleet_commander.h"

#include <wolf_controller_utils/converters.h>
#include <wolf_controller_utils/geometry.h>
#include <wolf_navigation_utils/common/common.h>

#include <nav_msgs/GetPlan.h>
#include <nav_msgs/Path.h>

using namespace wolf_navigation_utils;
using namespace wolf_controller_utils;

// Possible idea
// Formation setup
// The leader is defined as the closest robot to its final goal
// the other robots are defined as wingmen (DONE)
// To create the starting position of the formation,
// move the wingmen wrt the leader and the selected formation
// the leader has only to rotate in place if needed to re-orient
// when the robots are ready, start the navigation

// Formation navigation
// Get the global plan of the leader ex. /ras_1/move_base/NavfnROS/plan
// for each element of the plan, apply the formation transform
// publish the new plan for each robot as via points of
// /ras_2/move_base/TebLocalPlannerROS/via_points

// GUI
// Add a menu list to:
// unregister a robot
// select if the robot is in compact or loose formation (DONE)
// if in compat formation, it will follow the formation setup and navigation
// otherwise it only receives the final formation goal

FleetCommander::FleetCommander()
  :leader_(nullptr)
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
  if(agents_.size())
  {

    unsigned int idx = 0;

    Eigen::Affine3d ref_T_leader, map_T_ref, map_T_wingman, leader_T_wingman, map_T_leader, map_T_map;

    tf2::convert(ref.pose,ref_T_leader);

    updateAgentRelativePoses();

    std::lock_guard<std::mutex> lg(mtx_);

  // Fleet management

  // 1) Setup
   // for (auto& agent : agents_)
   // {
   //   if(agent->getAgentName()!=leader_->getAgentName())
   //   {
   //     map_T_leader = pose_getter_.getAffine3d(leader_->getTFPrefix()+MAP_FRAME,leader_->getTFPrefix()+leader_->getBaseLinkName());
   //     map_T_map = pose_getter_.getAffine3d(agent->getTFPrefix()+MAP_FRAME,leader_->getTFPrefix()+MAP_FRAME);
   //     leader_T_wingman = relative_poses_[idx];
   //     map_T_wingman = map_T_map * map_T_leader * leader_T_wingman;
   //     agent->goTo(map_T_wingman);
   //   }
   //   idx++;
   // }

    std::string make_plan_srv = "/"+leader_->getAgentName()+"/move_base/make_plan";
    nav_msgs::GetPlan srv_msg;
    srv_msg.request.start.header.stamp = ros::Time::now();
    srv_msg.request.start.header.frame_id = leader_->getTFPrefix()+MAP_FRAME;
    srv_msg.request.start.pose = pose_getter_.getPose(leader_->getTFPrefix()+MAP_FRAME,leader_->getTFPrefix()+leader_->getBaseLinkName());
    srv_msg.request.goal = ref;
    if(ros::service::waitForService(make_plan_srv))
    {
      if(!ros::service::call(make_plan_srv,srv_msg))
      {
        ROS_ERROR("[FleetCommander] leader can not create a valid plan abort");
        return;
      }
      else
        ROS_INFO("[FleetCommander] got leader plan");

    }

    // 2) Navigation
    for (auto& agent : agents_)
    {
      switch(agent->getFormation())
      {

       case FleetAgent::formation_t::LOOSE:

        map_T_ref = pose_getter_.getAffine3d(agent->getTFPrefix()+MAP_FRAME,ref.header.frame_id);
        leader_T_wingman = relative_poses_[idx];
        map_T_wingman = map_T_ref * ref_T_leader * leader_T_wingman;
        agent->goTo(map_T_wingman);
        break;

      case FleetAgent::formation_t::COMPACT:

        if(agent->getAgentName() != leader_->getAgentName())
        {
          Eigen::Affine3d map_T_ref;
          Eigen::Affine3d plan_T_leader;
          Eigen::Affine3d map_T_plan = pose_getter_.getAffine3d(agent->getTFPrefix()+MAP_FRAME,srv_msg.response.plan.header.frame_id);
          leader_T_wingman = relative_poses_[idx];
          auto wingman_path = srv_msg.response.plan;
          for(unsigned int i = 0; i < srv_msg.response.plan.poses.size(); i ++)
          {
            auto header = wingman_path.poses[i].header;
            tf2::convert(wingman_path.poses[i].pose,plan_T_leader);
            map_T_wingman = map_T_plan * plan_T_leader * leader_T_wingman;
            tf2::convert(ref_T_leader,wingman_path.poses[i].pose);
            wingman_path.poses[i].header = header;
            wingman_path.poses[i].header.frame_id = agent->getTFPrefix()+MAP_FRAME;
          }
          agent->sendPath(wingman_path);
        }
        else
        {
          agent->sendPath(srv_msg.response.plan);
        }

        break;

      };


      idx++;
    }

  }
  else
    ROS_WARN("[FleetCommander] there are no agents in the fleet, have you registered any?");
}

void FleetCommander::defineLeader()
{
  if(agents_.size())
  {
    if(leader_ == nullptr)
      leader_ = agents_.begin()->get();
    // Change color for the leader and reset the color for the wingmen
    for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); it++)
    {
      auto current_agent = it->get();
      if(current_agent->getAgentName()!=leader_->getAgentName())
        current_agent->setMarkerColor(0.5,0.5,0.5); // Gray
      else
        current_agent->setMarkerColor(0.0,1.0,0.0); // Green
    }
  }
  else
  {
    leader_ = nullptr;
  }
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
      interactive_marker_server_->setCallback(new_agent->getAgentName(),boost::bind(&FleetCommander::updateAgentRelativePoses,this));
      ROS_INFO("[FleetCommander] %s has been successfully registered in the fleet",req.data.c_str());
    }
    else
      res.success = false;
  }

  defineLeader();

  return res.success;
}

bool FleetCommander::unregisterAgentCB(wolf_msgs::stringRequest &req, wolf_msgs::stringResponse &res)
{
  std::lock_guard<std::mutex> lg(mtx_);
  unsigned int initial_size = agents_.size();
  std::string leader_name = "";
  if(leader_!=nullptr)
    leader_name = leader_->getAgentName();
  for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); )
  {
    auto agent_name = it->get()->getAgentName();
    if(agent_name == req.data)
    {
      it =  agents_.erase(it);
      if(agent_name == leader_name)
        leader_ = nullptr;
    }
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
    ROS_INFO("[FleetCommander] %s has been successfully removed from the fleet",req.data.c_str());
  }

  defineLeader();

  return res.success;
}

void FleetCommander::setLooseFormation()
{
  std::lock_guard<std::mutex> lg(mtx_);
  for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); it++)
    it->get()->setLooseFormation();
}

void FleetCommander::setCompactFormation()
{
  std::lock_guard<std::mutex> lg(mtx_);
  for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); it++)
    it->get()->setCompactFormation();
}

void FleetCommander::updateAgentRelativePoses()
{
  visualization_msgs::InteractiveMarker int_marker;
  Eigen::Affine3d map_T_map, map_T_leader, map_T_wingman, leader_T_wingman;

  std::lock_guard<std::mutex> lg(mtx_);
  relative_poses_.clear();
  relative_poses_.resize(agents_.size(),Eigen::Affine3d::Identity());
  unsigned int idx = 0;

  // Compute map_T_leader
  interactive_marker_server_->get(leader_->getAgentName(),int_marker);
  tf2::convert(int_marker.pose,map_T_leader);

  for(agents_list_t::iterator it = agents_.begin(); it != agents_.end(); it++)
  {
    auto current_agent = it->get();

    if(interactive_marker_server_->get(current_agent->getAgentName(),int_marker))
    {
      if(current_agent->getAgentName() != leader_->getAgentName())
      {
        map_T_map = pose_getter_.getAffine3d(leader_->getTFPrefix()+MAP_FRAME,current_agent->getTFPrefix()+MAP_FRAME);
        tf2::convert(int_marker.pose,map_T_wingman);
        leader_T_wingman = map_T_leader.inverse() * map_T_map * map_T_wingman;
        leader_T_wingman.rotation().normalized();
        relative_poses_[idx] = leader_T_wingman;
      }
    }
    idx++;
  }

}

