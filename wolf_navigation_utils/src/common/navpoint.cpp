#include "wolf_navigation_utils/common/navpoint.h"
#include "wolf_navigation_utils/common/common.h"
#include <tf/transform_datatypes.h>
#include <boost/filesystem.hpp>

namespace fs = boost::filesystem;

Navpoint::Navpoint(const unsigned int& id, const move_base_msgs::MoveBaseGoal& goal,
                   std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server,
                   const std::string& name, const double &color_r, const double &color_g, const double &color_b,
                   const bool& movable, const bool& menu)
{
  name_ = name + "_" + std::to_string(id);
  goal_ = goal;
  goal_.target_pose.pose.orientation = normalize(goal_.target_pose.pose.orientation);
  id_ = id;
  pause_time_ = 0.0;
  interactive_marker_server_ = interactive_marker_server;

  color_.a = 1.0;
  color_.r = color_r;
  color_.g = color_g;
  color_.b = color_b;

  movable_ = movable;
  menu_ = menu;
  save_map_on_reach_ = false;
  load_map_on_reach_ = false;
  selected_map_ = "";

  createInteractiveMarker(goal_, color_);
  updateMarkerColor();  // initial color setup
}

visualization_msgs::InteractiveMarker Navpoint::getInteractiveMarker() { return interactive_marker_; }
const std::string& Navpoint::getName() { return name_; }
const int& Navpoint::getId() { return id_; }
const double& Navpoint::getPauseTime() { return pause_time_; }
const move_base_msgs::MoveBaseGoal& Navpoint::getGoal() { return goal_; }

void Navpoint::updateGoalFeedback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr &feedback)
{
  geometry_msgs::Pose pose = feedback->pose;
  pose.orientation = normalize(pose.orientation);

  goal_.target_pose.pose = pose;
  interactive_marker_server_->setPose(name_, pose);
  update_connections_fun_();
}

void Navpoint::updateGoal(const move_base_msgs::MoveBaseGoal &goal)
{
  goal_ = goal;
  goal_.target_pose.pose.orientation = normalize(goal_.target_pose.pose.orientation);
  interactive_marker_server_->setPose(name_, goal_.target_pose.pose);
  update_connections_fun_();
}

void Navpoint::setUpdateConnectionsCallback(boost::function<void()> f) { update_connections_fun_ = f; }

void Navpoint::setPauseTime(const double& time)
{
  if (time >= 0.0)
  {
    pause_time_ = time;
    for (unsigned int i = 0; i < T_entries_.size(); i++)
      menu_handler_.setCheckState(T_entries_[i], interactive_markers::MenuHandler::UNCHECKED);

    menu_handler_.setCheckState(T_entries_[static_cast<unsigned int>(time)], interactive_markers::MenuHandler::CHECKED);
    menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
    ROS_INFO("[Navpoint] Set pause time of %f secs for Navpoint %i", time, getId());
    interactive_marker_server_->applyChanges();
  }
}

void Navpoint::createDeleteMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f)
{
  auto remove_entry = menu_handler_.insert("Delete", f);
  menu_handler_.setVisible(remove_entry, true);
  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
}

void Navpoint::createTimerMenuEntry()
{
  auto timer_entry = menu_handler_.insert("Timer");
  menu_handler_.setVisible(timer_entry, true);

  auto T_entry = menu_handler_.insert(timer_entry, "T [sec]");
  for (unsigned int i = 0; i < 11; i++)
  {
    std::ostringstream sec_opt;
    double sec = i * 1.0;
    sec_opt << sec;
    T_entries_.push_back(menu_handler_.insert(T_entry, sec_opt.str(), boost::bind(&Navpoint::setPauseTime, this, sec)));
    menu_handler_.setCheckState(T_entries_.back(), interactive_markers::MenuHandler::UNCHECKED);
  }

  menu_handler_.setCheckState(T_entries_.front(), interactive_markers::MenuHandler::CHECKED);
  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
}

void Navpoint::createSaveMapMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f)
{
  save_map_entry_ = menu_handler_.insert("Save map on reach", f);
  menu_handler_.setVisible(save_map_entry_, true);
  menu_handler_.setCheckState(save_map_entry_, interactive_markers::MenuHandler::UNCHECKED);
  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
}

void Navpoint::createLoadMapMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f)
{
  load_map_entry_ = menu_handler_.insert("Load map on reach", f);
  menu_handler_.setVisible(load_map_entry_, true);
  menu_handler_.setCheckState(load_map_entry_, interactive_markers::MenuHandler::UNCHECKED);
  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
}

void Navpoint::toggleSaveMapOnReach()
{
  save_map_on_reach_ = !save_map_on_reach_;

  if (save_map_on_reach_)
  {
    load_map_on_reach_ = false;
    menu_handler_.setCheckState(save_map_entry_, interactive_markers::MenuHandler::CHECKED);
    menu_handler_.setCheckState(load_map_entry_, interactive_markers::MenuHandler::UNCHECKED);
    ROS_INFO_STREAM("[Navpoint] Save map ON, Load map OFF at waypoint " << id_);
  }
  else
  {
    menu_handler_.setCheckState(save_map_entry_, interactive_markers::MenuHandler::UNCHECKED);
    ROS_INFO_STREAM("[Navpoint] Save map OFF at waypoint " << id_);
  }

  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
  interactive_marker_server_->applyChanges();
  updateMarkerColor();
}

void Navpoint::toggleLoadMapOnReach()
{
  load_map_on_reach_ = !load_map_on_reach_;

  if (load_map_on_reach_)
  {
    save_map_on_reach_ = false;
    menu_handler_.setCheckState(load_map_entry_, interactive_markers::MenuHandler::CHECKED);
    menu_handler_.setCheckState(save_map_entry_, interactive_markers::MenuHandler::UNCHECKED);
    ROS_INFO_STREAM("[Navpoint] Load map ON, Save map OFF at waypoint " << id_);
  }
  else
  {
    menu_handler_.setCheckState(load_map_entry_, interactive_markers::MenuHandler::UNCHECKED);
    ROS_INFO_STREAM("[Navpoint] Load map OFF at waypoint " << id_);
  }

  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
  interactive_marker_server_->applyChanges();
  updateMarkerColor();
}

bool Navpoint::isSaveMapOnReachOn() const { return save_map_on_reach_; }
bool Navpoint::isLoadMapOnReachOn() const { return load_map_on_reach_; }
std::string Navpoint::getSelectedMap() const { return selected_map_; }

void Navpoint::createSelectMapMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f,
                                        const std::vector<std::string>& maps)
{
  auto select_map_entry = menu_handler_.insert("Select Map");

  for (const auto& map : maps)
  {
    auto entry = menu_handler_.insert(select_map_entry, map, f);  // using mapSelectionCallback
    map_menu_entries_[entry] = map;
    menu_handler_.setCheckState(entry, interactive_markers::MenuHandler::UNCHECKED);
  }

  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
}

void Navpoint::mapSelectionCallback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr& feedback)
{
  setSelectedMap(feedback->menu_entry_id);
}

void Navpoint::setSelectedMap(uint32_t entry_id)
{
  auto it = map_menu_entries_.find(entry_id);
  if (it != map_menu_entries_.end())
  {
    selected_map_ = it->second;

    for (const auto& e : map_menu_entries_)
      menu_handler_.setCheckState(e.first, interactive_markers::MenuHandler::UNCHECKED);

    menu_handler_.setCheckState(entry_id, interactive_markers::MenuHandler::CHECKED);
    menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
    interactive_marker_server_->applyChanges();

    ROS_INFO_STREAM("[Navpoint] Selected map for waypoint " << id_ << ": " << selected_map_);
  }
}

void Navpoint::updateMarkerColor()
{
  if (save_map_on_reach_)
  {
    color_.r = 0.0;
    color_.g = 1.0;
    color_.b = 0.0;
  }
  else if (load_map_on_reach_)
  {
    color_.r = 1.0;
    color_.g = 0.0;
    color_.b = 0.0;
  }
  else
  {
    color_.r = 0.0;
    color_.g = 0.0;
    color_.b = 1.0;
  }

  for (auto& control : interactive_marker_.controls)
  {
    for (auto& marker : control.markers)
    {
      marker.color = color_;
    }
  }

  interactive_marker_server_->insert(interactive_marker_);
  menu_handler_.apply(*interactive_marker_server_, interactive_marker_.name);
  interactive_marker_server_->applyChanges();
}

void Navpoint::createInteractiveMarker(const move_base_msgs::MoveBaseGoal& goal, const std_msgs::ColorRGBA &color)
{
  visualization_msgs::Marker marker;
  marker.type = marker.MESH_RESOURCE;
  marker.action = marker.ADD;
  marker.mesh_use_embedded_materials = false;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.color = color;
  marker.mesh_resource = "package://wolf_navigation_utils/media/navpoint.dae";

  interactive_marker_.name = name_;
  interactive_marker_.pose.position = goal.target_pose.pose.position;
  interactive_marker_.pose.orientation = normalize(goal.target_pose.pose.orientation);
  interactive_marker_.header = goal.target_pose.header;
  interactive_marker_.description = name_;

  if (movable_)
  {
    visualization_msgs::Marker sphere_marker;
    sphere_marker.color.b = 1.0;
    sphere_marker.color.a = 1.0;
    sphere_marker.scale.x = 0.3;
    sphere_marker.scale.y = 0.3;
    sphere_marker.scale.z = 0.3;
    sphere_marker.type = visualization_msgs::Marker::SPHERE;

    visualization_msgs::Marker arrow_marker;
    arrow_marker.color.b = 1.0;
    arrow_marker.color.a = 1.0;
    arrow_marker.scale.x = 0.5;
    arrow_marker.scale.y = 0.1;
    arrow_marker.scale.z = 0.1;
    arrow_marker.type = visualization_msgs::Marker::ARROW;
    arrow_marker.pose.position.z = 1.0;
    arrow_marker.pose.orientation.w = 1;
    arrow_marker.pose.orientation.y = -1;

    visualization_msgs::InteractiveMarkerControl move_plane;
    move_plane.always_visible = true;
    move_plane.orientation.w = 1;
    move_plane.orientation.y = 1;
    move_plane.markers.push_back(sphere_marker);
    move_plane.interaction_mode = visualization_msgs::InteractiveMarkerControl::MOVE_PLANE;
    move_plane.name = "translation_xy";
    interactive_marker_.controls.push_back(move_plane);

    visualization_msgs::InteractiveMarkerControl move_z;
    move_z.always_visible = true;
    move_z.orientation.w = 1;
    move_z.orientation.y = 1;
    move_z.markers.push_back(arrow_marker);
    move_z.interaction_mode = visualization_msgs::InteractiveMarkerControl::MOVE_AXIS;
    move_z.name = "translation_z";
    interactive_marker_.controls.push_back(move_z);

    visualization_msgs::InteractiveMarkerControl rotate_axis;
    rotate_axis.always_visible = true;
    rotate_axis.orientation.w = 1;
    rotate_axis.orientation.y = 1;
    rotate_axis.interaction_mode = visualization_msgs::InteractiveMarkerControl::ROTATE_AXIS;
    rotate_axis.name = "orientation";
    interactive_marker_.controls.push_back(rotate_axis);
  }

  visualization_msgs::InteractiveMarkerControl menu_control;
  menu_control.interaction_mode = visualization_msgs::InteractiveMarkerControl::BUTTON;
  menu_control.markers.push_back(marker);
  menu_control.always_visible = menu_;
  interactive_marker_.controls.push_back(menu_control);
}
