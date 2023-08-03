#include "wolf_navigation_utils/common/navpoint.h"
#include "wolf_navigation_utils/common/common.h"
#include <tf/transform_datatypes.h>


Navpoint::Navpoint(const unsigned int& id, const move_base_msgs::MoveBaseGoal& goal, std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server,
                   const std::string& name, const double &color_r, const double &color_g, const double &color_b, const bool& movable, const bool& menu)
{
  name_ = name+"_"+std::to_string(id);
  goal_ = goal;
  id_   = id;
  pause_time_ = 0.0;
  interactive_marker_server_ = interactive_marker_server;

  // Default color is blue
  std_msgs::ColorRGBA color;
  color.a = 1.0;
  color.r = color_r;
  color.g = color_g;
  color.b = color_b;

  movable_ = movable;
  menu_ = menu;

  createInteractiveMarker(createMarker(id,goal,color));
}

visualization_msgs::InteractiveMarker Navpoint::getInteractiveMarker()
{
  return interactive_marker_;
}

const std::string& Navpoint::getName()
{
  return name_;
}

const int& Navpoint::getId()
{
  return id_;
}

const double& Navpoint::getPauseTime()
{
  return pause_time_;
}

const move_base_msgs::MoveBaseGoal& Navpoint::getGoal()
{
  return goal_;
}

void Navpoint::updateGoalFeedback( const visualization_msgs::InteractiveMarkerFeedbackConstPtr &feedback )
{
  goal_.target_pose.pose = feedback->pose;

  update_connections_fun_();
}

void Navpoint::updateGoal(const move_base_msgs::MoveBaseGoal &goal)
{
  goal_ = goal;

  interactive_marker_server_->setPose(name_,goal_.target_pose.pose);

  update_connections_fun_();
}

void Navpoint::setUpdateConnectionsCallback(boost::function<void()> f)
{
  update_connections_fun_ = f;
}

void Navpoint::setPauseTime(const double& time)
{
  if(time>=0.0)
  {
    pause_time_ = time;

    for(unsigned int i=0; i<T_entries_.size();i++)
      menu_handler_.setCheckState(T_entries_[i],interactive_markers::MenuHandler::UNCHECKED);

    menu_handler_.setCheckState(T_entries_[static_cast<unsigned int>(time)],interactive_markers::MenuHandler::CHECKED);
    menu_handler_.apply(*interactive_marker_server_,interactive_marker_.name);
    ROS_INFO("[Navpoint] Set pause time of %f secs for Navpoints %i",time,getId());
    interactive_marker_server_->applyChanges();
  }
}

void Navpoint::createDeleteMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f)
{
  auto remove_entry = menu_handler_.insert("Delete",f);
  menu_handler_.setVisible(remove_entry,true);
  menu_handler_.apply(*interactive_marker_server_,interactive_marker_.name);
}

void Navpoint::createTimerMenuEntry()
{
  auto timer_entry = menu_handler_.insert("Timer");
  menu_handler_.setVisible(timer_entry, true);

  auto T_entry = menu_handler_.insert(timer_entry, "T [sec]");
  for (unsigned int i = 0; i < 11; i++ ) // 11 entries
  {
    std::ostringstream sec_opt;
    double sec = i * 1.0; // Make increments of 1s
    sec_opt << sec;
    T_entries_.push_back(menu_handler_.insert(T_entry,sec_opt.str(),boost::bind(&Navpoint::setPauseTime,this,sec)));
    menu_handler_.setCheckState(T_entries_.back(),interactive_markers::MenuHandler::UNCHECKED);
  }
  menu_handler_.setCheckState(T_entries_.front(),interactive_markers::MenuHandler::CHECKED);
  menu_handler_.apply(*interactive_marker_server_,interactive_marker_.name);
}

void Navpoint::createInteractiveMarker(const visualization_msgs::Marker& marker)
{
  interactive_marker_.name = name_;
  interactive_marker_.pose = marker.pose;
  interactive_marker_.header = marker.header;
  interactive_marker_.description = name_;

  visualization_msgs::InteractiveMarkerControl menu_control;
  menu_control.interaction_mode = visualization_msgs::InteractiveMarkerControl::BUTTON;
  menu_control.markers.push_back(marker);

  if(menu_)
    menu_control.always_visible = true;
  else
    menu_control.always_visible = false;

  interactive_marker_.controls.push_back(menu_control);

  // Add the control
  if(movable_)
  {
    visualization_msgs::InteractiveMarkerControl move_plane;
    move_plane.always_visible = true;
    move_plane.orientation.w = 1;
    move_plane.orientation.x = 0;
    move_plane.orientation.y = 1;
    move_plane.orientation.z = 0;
    visualization_msgs::Marker move_plane_marker;
    move_plane_marker.color.b = 1.0;
    move_plane_marker.color.a = 1.0;
    move_plane_marker.scale.x = 0.3;
    move_plane_marker.scale.y = 0.3;
    move_plane_marker.type = visualization_msgs::Marker::SPHERE;
    move_plane.markers.push_back(move_plane_marker);
    move_plane.interaction_mode = visualization_msgs::InteractiveMarkerControl::MOVE_PLANE;
    move_plane.name = "translation";
    interactive_marker_.controls.push_back(move_plane);

    visualization_msgs::InteractiveMarkerControl rotate_axis;
    rotate_axis.always_visible = true;
    rotate_axis.orientation.w = 1;
    rotate_axis.orientation.x = 0;
    rotate_axis.orientation.y = 1;
    rotate_axis.orientation.z = 0;
    rotate_axis.interaction_mode = visualization_msgs::InteractiveMarkerControl::ROTATE_AXIS;
    rotate_axis.name = "orientation";
    interactive_marker_.controls.push_back(rotate_axis);
  }
}

visualization_msgs::Marker Navpoint::createMarker(const unsigned int& id, const move_base_msgs::MoveBaseGoal& Navpoint, const std_msgs::ColorRGBA& color)
{
  visualization_msgs::Marker marker;

  marker.header.frame_id = Navpoint.target_pose.header.frame_id;
  marker.header.stamp = Navpoint.target_pose.header.stamp;
  marker.ns = "wolf_navigation";
  marker.id = id;
  marker.frame_locked = 1;
  marker.type = marker.MESH_RESOURCE;
  marker.action = marker.ADD;
  marker.mesh_use_embedded_materials = false;
  marker.pose.position.x = Navpoint.target_pose.pose.position.x;
  marker.pose.position.y = Navpoint.target_pose.pose.position.y;
  marker.pose.position.z = Navpoint.target_pose.pose.position.z;

  marker.pose.orientation = normalize(Navpoint.target_pose.pose.orientation);

  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.color = color;
  marker.mesh_resource = "package://wolf_navigation_utils/media/navpoint.dae";

  return marker;
}



