#include "wolf_navigation_utils/fleet/fleet_agent.h"

using namespace wolf_navigation_utils;
using namespace wolf_controller_utils;

FleetAgent::FleetAgent(const std::string& agent_name)
  :tf_prefix_(agent_name)
  ,agent_name_(agent_name)
  ,base_link_name_("base_link")
  ,gps_map_converter_(nullptr)
{
  tf_prefix_ = agent_name_;
  fixTFprefix(tf_prefix_);

  marker_color_.r = 0.5;
  marker_color_.g = 0.5;
  marker_color_.b = 0.5;
}

FleetAgent::~FleetAgent()
{
  interactive_marker_server_->erase(agent_name_);
  interactive_marker_server_->applyChanges();
}

bool FleetAgent::init(ros::NodeHandle& nh, std::shared_ptr<interactive_markers::InteractiveMarkerServer>& server)
{
  std::string gps_topic;
  nh.getParam("/"+agent_name_+"/wolf_navigation/goto/gps_topic", gps_topic);

  std::string robot_description_param          = "/"+agent_name_+"/robot_description";
  std::string robot_description_semantic_param = "/"+agent_name_+"/robot_description_semantic";

  if(nh.hasParam(robot_description_param))
  {
    // Create URDF model
    urdf_model_.initParam(robot_description_param);
    urdf_model_.getLinks(links_);

    // Create SRDF model
    if(nh.hasParam(robot_description_semantic_param))
    {
      std::string srdf;
      nh.getParam(robot_description_semantic_param,srdf);
      srdf_model_.initString(urdf_model_,srdf);

      // Retrieve base_link info
      auto groups = srdf_model_.getGroups();
      for(unsigned int i=0;i < groups.size(); i++)
      {
          const auto& links  = groups[i].links_;
          if(groups[i].name_.find("base") != std::string::npos)
            base_link_name_ = links[0]; // Get the first entry
      }
    }
    else
    {
      ROS_WARN("[FleetAgent] %s does not exist!",robot_description_semantic_param.c_str());
      return false;
    }
  }
  else
  {
    ROS_WARN("[FleetAgent] %s does not exist!",robot_description_param.c_str());
    return false;
  }

  interactive_marker_server_ = server;

  // Initialize the interactive marker
  interactive_marker_server_->insert(createInteractiveMarker(pose_getter_.getPose(tf_prefix_+MAP_FRAME,tf_prefix_+base_link_name_)));
  createInteractiveMarkerMenu();
  interactive_marker_server_->applyChanges();

  gps_map_converter_ = std::make_shared<GpsMapConverter>(nh);
  gps_map_converter_->init(tf_prefix_,gps_topic);

  goto_gps_pub_  = nh.advertise<sensor_msgs::NavSatFix>("/"+agent_name_+"/wolf_navigation/goto/gps", 10);
  goto_pose_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/"+agent_name_+"/wolf_navigation/goto/pose", 10);

  return true;
}

const std::string &FleetAgent::getTFPrefix()
{
  return tf_prefix_;
}

const std::string& FleetAgent::getAgentName()
{
  return agent_name_;
}

const std::string &FleetAgent::getBaseLinkName()
{
  return base_link_name_;
}

GpsMapConverter* FleetAgent::getGpsMapConverter() const
{
  return gps_map_converter_.get();
}

visualization_msgs::MarkerArray FleetAgent::createMarker(const geometry_msgs::Pose& ref)
{
  visualization_msgs::MarkerArray agent_marker;

  Eigen::Affine3d map_T_ref, base_T_link, map_T_link;
  tf2::convert(ref, map_T_ref);

  map_T_ref.translation().z() = pose_getter_.getAffine3d(tf_prefix_+MAP_FRAME,tf_prefix_+base_link_name_).translation().z(); // Just to get the height

  if(links_.size()>0)
  {
    visualization_msgs::Marker link_marker;

    for(unsigned int i = 0; i<links_.size(); i++)
    {
      if(links_[i]->visual && links_[i]->visual->geometry->type == urdf::Geometry::MESH)
      {
        auto mesh = std::static_pointer_cast<urdf::Mesh>(links_[i]->visual->geometry);
        link_marker.type = visualization_msgs::Marker::MESH_RESOURCE;
        link_marker.action = visualization_msgs::Marker::MODIFY;
        link_marker.id = i;
        link_marker.frame_locked = 1;
        link_marker.header.frame_id = tf_prefix_+MAP_FRAME;
        link_marker.mesh_resource = mesh->filename;
        link_marker.mesh_use_embedded_materials = false;
        link_marker.scale.x = mesh->scale.x;
        link_marker.scale.y = mesh->scale.y;
        link_marker.scale.z = mesh->scale.z;
        link_marker.color = marker_color_;
        link_marker.color.a = 0.9;
        if(links_[i]->name != base_link_name_)
        {
          base_T_link = pose_getter_.getAffine3d(tf_prefix_+base_link_name_,tf_prefix_+links_[i]->name);
        }
        else
        {
          base_T_link = Eigen::Affine3d::Identity();
        }
        map_T_link = map_T_ref * base_T_link;
        tf2::convert(map_T_link,link_marker.pose);
        agent_marker.markers.push_back(link_marker);
      }
    }
  }
  else
    ROS_WARN("[FleetAgent] Can not load the urdf model for agent %s",agent_name_.c_str());

  return agent_marker;
}

visualization_msgs::InteractiveMarker FleetAgent::createInteractiveMarker(const geometry_msgs::Pose& ref)
{

  visualization_msgs::InteractiveMarker interactive_marker;

  auto && marker = createMarker(ref);

  interactive_marker.controls.resize(2);

  interactive_marker.name        = agent_name_;
  interactive_marker.pose        = marker.markers[0].pose;
  interactive_marker.header      = marker.markers[0].header;
  interactive_marker.description = agent_name_;

  visualization_msgs::InteractiveMarkerControl menu_control;
  menu_control.interaction_mode = visualization_msgs::InteractiveMarkerControl::BUTTON;
  menu_control.always_visible = true;
  interactive_marker.controls.push_back(menu_control);

  // Add the control
  visualization_msgs::InteractiveMarkerControl move_plane;
  move_plane.always_visible = true;
  move_plane.orientation.w = 1;
  move_plane.orientation.x = 0;
  move_plane.orientation.y = 1;
  move_plane.orientation.z = 0;
  move_plane.markers = marker.markers;
  move_plane.interaction_mode = visualization_msgs::InteractiveMarkerControl::MOVE_PLANE;
  move_plane.name = "translation";
  interactive_marker.controls[TRANSLATION] = move_plane;

  visualization_msgs::InteractiveMarkerControl rotate_axis;
  rotate_axis.always_visible = true;
  rotate_axis.orientation.w = 1;
  rotate_axis.orientation.x = 0;
  rotate_axis.orientation.y = 1;
  rotate_axis.orientation.z = 0;
  rotate_axis.interaction_mode = visualization_msgs::InteractiveMarkerControl::ROTATE_AXIS;
  rotate_axis.name = "orientation";
  interactive_marker.controls[ORIENTATION] = rotate_axis;

  return interactive_marker;
}

void FleetAgent::goTo(const sensor_msgs::NavSatFix& gps)
{
  if(gps_map_converter_->isGpsEnabled())
  {
    geometry_msgs::Pose pose;

    gps_map_converter_->gpsToMap(gps.latitude,gps.longitude,0.0,pose); // FIXME missing yaw

    interactive_marker_server_->insert(createInteractiveMarker(pose));
    interactive_marker_server_->applyChanges();

    // Send commands
    goto_gps_pub_.publish(gps);

    ROS_INFO("[FleetAgent] sending gps location (%f,%f) to %s",gps.latitude,gps.longitude,agent_name_.c_str());
  }
}

void FleetAgent::goTo(const geometry_msgs::Pose& pose, bool send_gps_coord)
{

  interactive_marker_server_->insert(createInteractiveMarker(pose));
  interactive_marker_server_->applyChanges();

  if(gps_map_converter_->isGpsEnabled() && send_gps_coord)
  {
    double lat, lon, yaw;

    gps_map_converter_->mapToGps(pose,lat,lon,yaw);

    sensor_msgs::NavSatFix gps;
    gps.latitude  = lat;
    gps.longitude = lon;

    // Send commands
    goto_gps_pub_.publish(gps);
    ROS_INFO("[FleetAgent] sending gps location (%f,%f) to %s",lat,lon,agent_name_.c_str());
  }
  else
  {
    geometry_msgs::PoseStamped pose_stamped;
    pose_stamped.pose = pose;
    pose_stamped.header.frame_id = tf_prefix_ + MAP_FRAME;
    pose_stamped.header.stamp = ros::Time::now();

    // Send commands
    goto_pose_pub_.publish(pose_stamped);
    ROS_INFO("[FleetAgent] sending pose location (%f,%f) to %s",pose.position.x,pose.position.y,agent_name_.c_str());
  }
}

void FleetAgent::goTo(const Eigen::Affine3d& pose, bool send_gps_coord)
{
  geometry_msgs::Pose pose_msg;
  tf2::convert(pose,pose_msg);
  goTo(pose_msg,send_gps_coord);
}

void FleetAgent::setFormation(FleetAgent::formation_t formation)
{
  formation_ = formation;
}

FleetAgent::formation_t FleetAgent::getFormation()
{
  return formation_;
}

void FleetAgent::setLooseFormation()
{
  formation_ = FleetAgent::formation_t::LOOSE;
  menu_handler_.setCheckState(compact_entry_,interactive_markers::MenuHandler::UNCHECKED);
  menu_handler_.setCheckState(loose_entry_,interactive_markers::MenuHandler::CHECKED);
  menu_handler_.apply(*interactive_marker_server_,agent_name_);
  interactive_marker_server_->applyChanges();

  ROS_INFO("[FleetAgent] set loose formation for %s",agent_name_.c_str());
}

void FleetAgent::setCompactFormation()
{
  formation_ = FleetAgent::formation_t::COMPACT;
  menu_handler_.setCheckState(compact_entry_,interactive_markers::MenuHandler::CHECKED);
  menu_handler_.setCheckState(loose_entry_,interactive_markers::MenuHandler::UNCHECKED);
  menu_handler_.apply(*interactive_marker_server_,agent_name_);
  interactive_marker_server_->applyChanges();

  ROS_INFO("[FleetAgent] set compact formation for %s",agent_name_.c_str());
}

void FleetAgent::setMarkerColor(const double& r, const double& g, const double& b)
{
  //visualization_msgs::InteractiveMarker int_marker;
  //interactive_marker_server_->get(agent_name_,int_marker);
  //unsigned int n_markers = int_marker.controls[FleetAgent::TRANSLATION].markers.size();
  //for(unsigned int i=0; i<n_markers; i++)
  //{
  //  int_marker.controls[FleetAgent::TRANSLATION].markers[i].color.r = r;
  //  int_marker.controls[FleetAgent::TRANSLATION].markers[i].color.g = g;
  //  int_marker.controls[FleetAgent::TRANSLATION].markers[i].color.b = b;
  //}
  //interactive_marker_server_->insert(int_marker);
  //interactive_marker_server_->applyChanges();

  marker_color_.r = r;
  marker_color_.g = g;
  marker_color_.b = b;
}


void FleetAgent::createInteractiveMarkerMenu()
{
  auto formation_entry = menu_handler_.insert("Formation");
  menu_handler_.setVisible(formation_entry, true);
  loose_entry_ = menu_handler_.insert(formation_entry,"Loose",boost::bind(&FleetAgent::setLooseFormation,this));
  compact_entry_ = menu_handler_.insert(formation_entry,"Compact",boost::bind(&FleetAgent::setCompactFormation,this));
  menu_handler_.setCheckState(loose_entry_,interactive_markers::MenuHandler::CHECKED);
  menu_handler_.setCheckState(compact_entry_,interactive_markers::MenuHandler::UNCHECKED);
  menu_handler_.apply(*interactive_marker_server_,agent_name_);
}
