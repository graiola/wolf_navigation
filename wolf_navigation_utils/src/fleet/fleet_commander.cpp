#include "wolf_navigation_utils/fleet/fleet_commander.h"

using namespace wolf_navigation_utils;

FleetCommander::FleetCommander()
{
}

FleetCommander::~FleetCommander()
{
}

void FleetCommander::init(ros::NodeHandle& nh)
{
  nh_ = nh;

  std::string tf_prefix = "";
  nh.getParam("tf_prefix", tf_prefix);

  // Add ROS services, publishers and subscribers
  register_srv_    = nh_.advertiseService("register_member",    &FleetCommander::registerMemberCB,   this);
  unregister_srv_  = nh_.advertiseService("unregister_member",  &FleetCommander::unregisterMemberCB, this);

  pose_sub_ = nh_.subscribe("goto_pose", 1, &FleetCommander::poseCallback, this);
  gps_sub_  = nh_.subscribe("goto_gps",  1, &FleetCommander::gpsCallback,  this);
}

void FleetCommander::poseCallback(const geometry_msgs::PoseStamped& pose)
{
  double lat, lon, yaw;
  unsigned int idx = 0;
  geometry_msgs::Pose central_pose = pose.pose;
  geometry_msgs::Pose current_pose = pose.pose;

  std::lock_guard<std::mutex> lg(mtx_);

  // Fleet management
  if(members_.size())
  {
    // If outdoor, convert the pose to gps
    // and send it to goto task

    for (auto const& member : members_)
    {
      if(member.gps_map_converter_->isGpsEnabled())
      {

        current_pose = central_pose;

        current_pose.position.x = central_pose.position.x - idx*3.5; // [m] // FIXME hardcoded

        member.gps_map_converter_->mapToGps(current_pose,lat,lon,yaw);

        sensor_msgs::NavSatFix gps_msg;
        gps_msg.latitude = lat;
        gps_msg.longitude = lon;

        // Send commands
        auto pub = nh_.advertise<sensor_msgs::NavSatFix>("/"+member.name_+"/wolf_navigation/goto/gps", 1); // FIXME hardcoded
        while(pub.getNumSubscribers()==0)
        {
          sleep(1);
        }
        pub.publish(gps_msg);

        ROS_INFO("[FleetCommander] sending gps location (%f,%f) to %s",lat,lon,member.name_.c_str());

        idx++;
      }
    }
  }
  else
    ROS_WARN("[FleetCommander] there are no robots in the fleet, have you registered any?");

}

void FleetCommander::gpsCallback(const sensor_msgs::NavSatFix& gps)
{
  std::lock_guard<std::mutex> lg(mtx_);
}

bool FleetCommander::registerMemberCB(wolf_msgs::stringRequest &req, wolf_msgs::stringResponse &res)
{
  std::lock_guard<std::mutex> lg(mtx_);
  res.success = true;
  for(members_list_t::iterator it = members_.begin(); it != members_.end(); )
  {
    if(it->name_ == req.data)
    {
      ROS_WARN("[FleetCommander] robot %s is already registered in the fleet",req.data.c_str());
      res.success = false;
      break;
    }
    it++;
  }
  if(res.success == true)
  {
    members_.push_back(FleetMember(req.data));
    members_.back().init(nh_);
    ROS_INFO("[FleetCommander] %s has been successfully registered in the fleet",req.data.c_str());
  }
  return res.success;
}

bool FleetCommander::unregisterMemberCB(wolf_msgs::stringRequest &req, wolf_msgs::stringResponse &res)
{
  std::lock_guard<std::mutex> lg(mtx_);
  unsigned int initial_size = members_.size();
  for(members_list_t::iterator it = members_.begin(); it != members_.end(); )
  {
    if(it->name_ == req.data)
      it =  members_.erase(it);
    else
      it++;
  }

  if(members_.size() == initial_size)
  {
    res.success = false;
    ROS_WARN("[FleetCommander] %s is not part of the fleet",req.data.c_str());
  }
  else
  {
    res.success = true;
    ROS_INFO("[FleetCommander] %s has been successfully removed from the fleet",req.data.c_str());
  }

  return res.success;
}
