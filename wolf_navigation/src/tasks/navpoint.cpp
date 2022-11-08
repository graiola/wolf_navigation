#include "wolf_navigation/tasks/navpoint.h"
#include "wolf_navigation/tasks/common.h"
#include <tf/transform_datatypes.h>


Navpoint::Navpoint(const unsigned int& id, const move_base_msgs::MoveBaseGoal& goal, std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server,
                   const std::string& name, const double &color_r, const double &color_g, const double &color_b)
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

  createMarker(id,goal,color);

  menu_control_.interaction_mode = visualization_msgs::InteractiveMarkerControl::BUTTON;
  menu_control_.always_visible = true;
  menu_control_.markers.push_back( marker_ );

  createInteractiveMarker(marker_,color);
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

void Navpoint::updateGoal( const visualization_msgs::InteractiveMarkerFeedbackConstPtr &feedback )
{
  goal_.target_pose.pose = feedback->pose;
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
    ROS_INFO("Set pause time of %f secs for Navpoints %i",time,getId());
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

void Navpoint::createInteractiveMarker(const visualization_msgs::Marker& marker, const std_msgs::ColorRGBA& color)
{
  interactive_marker_.name = name_;
  interactive_marker_.pose = marker.pose;
  interactive_marker_.header = marker.header;
  interactive_marker_.description = name_;
  interactive_marker_.controls.push_back(menu_control_);

  // Add the control
  visualization_msgs::InteractiveMarkerControl control;
  //control.markers.push_back(marker);
  control.orientation.w = 1;
  control.orientation.x = 0;
  control.orientation.y = 1;
  control.orientation.z = 0;
  control.interaction_mode = visualization_msgs::InteractiveMarkerControl::ROTATE_AXIS;
  interactive_marker_.controls.push_back(control);
  control.interaction_mode = visualization_msgs::InteractiveMarkerControl::MOVE_PLANE;
  interactive_marker_.controls.push_back(control);
}

void Navpoint::createMarker(const unsigned int& id, const move_base_msgs::MoveBaseGoal& Navpoint, const std_msgs::ColorRGBA& color)
{
  marker_.header.frame_id = Navpoint.target_pose.header.frame_id;
  marker_.header.stamp = Navpoint.target_pose.header.stamp;
  marker_.ns = "wolf_navigation";
  marker_.id = id;
  marker_.frame_locked = 1;
  marker_.type = marker_.MESH_RESOURCE;
  marker_.action = marker_.ADD;
  marker_.mesh_use_embedded_materials = false;
  marker_.pose.position.x = Navpoint.target_pose.pose.position.x;
  marker_.pose.position.y = Navpoint.target_pose.pose.position.y;
  marker_.pose.position.z = Navpoint.target_pose.pose.position.z;
  marker_.pose.orientation.x = Navpoint.target_pose.pose.orientation.x;
  marker_.pose.orientation.y = Navpoint.target_pose.pose.orientation.y;
  marker_.pose.orientation.z = Navpoint.target_pose.pose.orientation.z;
  marker_.pose.orientation.w = Navpoint.target_pose.pose.orientation.w;
  marker_.scale.x = 1.0;
  marker_.scale.y = 1.0;
  marker_.scale.z = 1.0;
  marker_.color = color;
  marker_.mesh_resource = "package://wolf_navigation/media/navpoint.dae";
}



