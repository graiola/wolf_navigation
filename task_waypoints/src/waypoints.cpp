#include "task_waypoints/waypoints.h"

#define Z_OFFSET 0.01 // NOTE: this is needed to be able to correctly interact with the interactive marker

Waypoints::Waypoints(const std::string& waypoints_topic,const std::string& maps_path, const std::string& name)
  :connect_ends_(false),maps_path_(maps_path),name_(name)
{
  interactive_marker_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>("waypoints");
  add_waypoint_sub_ = nh_.subscribe(waypoints_topic, 1000, &Waypoints::addWaypointCallback, this);
  connections_pub_  = nh_.advertise<visualization_msgs::MarkerArray>("waypoints/connections", 10);
}

void Waypoints::addWaypoint(const move_base_msgs::MoveBaseGoal& goal, const double& pause_time, const int& id)
{
  std::lock_guard<std::mutex> lk(mtx_);

  // check if id exists
  //for(int i=0; i<list_.size(); i++)
  //  if(list_[i]->getId() == id)
  //  {
  //    ROS_WARN("[Waypoints] Waypoint %i already exists! Please remove the waypoint before adding a new one with the same id", id);
  //    return;
  //  }

  // check if id exists
  int id_to_modify = -1;
  for(int i=0; i<list_.size(); i++)
    if(list_[i]->getId() == id)
    {
      id_to_modify = i;
      break;
    }

  // Append a new waypoint
  if(id_to_modify == -1)
  {
    int id_waypoint = id;

    if(id_waypoint == -1)
      id_waypoint = static_cast<int>(assignId());

    double yaw = getGoalYaw(goal);

    ROS_INFO("[Waypoints] Add waypoint %i -> [x: %f, y: %f, z: %f, yaw: %f]",
             id_waypoint,goal.target_pose.pose.position.x,goal.target_pose.pose.position.y,goal.target_pose.pose.position.z,yaw);

    auto available_maps = loadAvailableMaps(maps_path_);

    list_.push_back(std::make_shared<Navpoint>(id_waypoint,goal,interactive_marker_server_,name_));

    // Visualize waypoint
    interactive_marker_server_->insert(list_.back()->getInteractiveMarker());
    list_.back()->createDeleteMenuEntry(boost::bind(&Waypoints::removeWaypoint,this,list_.back()->getId()));
    list_.back()->createTimerMenuEntry();
    list_.back()->createSaveMapMenuEntry(boost::bind(&Navpoint::toggleSaveMapOnReach, list_.back()));
    list_.back()->createLoadMapMenuEntry(boost::bind(&Navpoint::toggleLoadMapOnReach, list_.back()));
    list_.back()->createSelectMapMenuEntry(boost::bind(&Navpoint::mapSelectionCallback, list_.back(), _1), available_maps);
    list_.back()->setPauseTime(pause_time);
    list_.back()->setUpdateConnectionsCallback(boost::bind(&Waypoints::updateConnections,this));
    interactive_marker_server_->setCallback(list_.back()->getName(),boost::bind(&Navpoint::updateGoalFeedback,list_.back(),_1));
    interactive_marker_server_->applyChanges();

    cleanupConnections();
    updateConnections();
  }
  else // Modify the selected waypoint
  {
    double yaw = getGoalYaw(goal);

    ROS_INFO("[Waypoints] Modify waypoint %i -> [x: %f, y: %f, z: %f, yaw: %f]",
             id_to_modify,goal.target_pose.pose.position.x,goal.target_pose.pose.position.y,goal.target_pose.pose.position.z,yaw);

    auto wp = list_[static_cast<unsigned int>(id_to_modify)];
    wp->updateGoal(goal);
    wp->setPauseTime(pause_time);
  }


}

void Waypoints::addWaypoint(const geometry_msgs::TransformStamped& transform, const double& pause_time, const int& id)
{
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id    = transform.header.frame_id;
  goal.target_pose.header.stamp       = transform.header.stamp;
  goal.target_pose.pose.position.x    = transform.transform.translation.x;
  goal.target_pose.pose.position.y    = transform.transform.translation.y;
  goal.target_pose.pose.position.z    = transform.transform.translation.z + Z_OFFSET;
  goal.target_pose.pose.orientation.x = transform.transform.rotation.x;
  goal.target_pose.pose.orientation.y = transform.transform.rotation.y;
  goal.target_pose.pose.orientation.z = transform.transform.rotation.z;
  goal.target_pose.pose.orientation.w = transform.transform.rotation.w;
  goal.target_pose.pose.orientation = normalize(goal.target_pose.pose.orientation);
  addWaypoint(goal,pause_time,id);
}

void Waypoints::addWaypoint(const geometry_msgs::PoseStamped& pose, const double& pause_time, const int& id)
{
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id    = pose.header.frame_id;
  goal.target_pose.header.stamp       = pose.header.stamp;
  goal.target_pose.pose.position.x    = pose.pose.position.x;
  goal.target_pose.pose.position.y    = pose.pose.position.y;
  goal.target_pose.pose.position.z    = pose.pose.position.z + Z_OFFSET;
  goal.target_pose.pose.orientation.x = pose.pose.orientation.x;
  goal.target_pose.pose.orientation.y = pose.pose.orientation.y;
  goal.target_pose.pose.orientation.z = pose.pose.orientation.z;
  goal.target_pose.pose.orientation.w = pose.pose.orientation.w;
  goal.target_pose.pose.orientation = normalize(goal.target_pose.pose.orientation);
  addWaypoint(goal,pause_time,id);
}

void Waypoints::addWaypoint(const geometry_msgs::PointStamped& point, const double& pause_time, const int& id)
{
  mtx_.lock();

  int id_waypoint = id;

  if(id_waypoint == -1)
    id_waypoint = static_cast<int>(assignId());

  move_base_msgs::MoveBaseGoal goal;
  // fill in the navigation goal message
  goal.target_pose.header.frame_id = point.header.frame_id;
  goal.target_pose.header.stamp    = point.header.stamp;
  goal.target_pose.pose.position.x = point.point.x;
  goal.target_pose.pose.position.y = point.point.y;
  goal.target_pose.pose.position.z = point.point.z + Z_OFFSET;

  // align the robot with the heading of the current waypoint wrt the previous one
  double yaw = 0.0;
  if(list_.size()!=0)
  {
    for(unsigned int i=0;i<list_.size();i++)
      if(list_[i]->getId() == id_waypoint - 1)
        yaw = std::atan2(point.point.y-list_[i]->getGoal().target_pose.pose.position.y,point.point.x-list_[i]->getGoal().target_pose.pose.position.x);
  }
  else
    yaw = std::atan2(point.point.y,point.point.x);

  tf2::Quaternion q;
  q.setRPY( 0., 0., yaw );
  goal.target_pose.pose.orientation.x = q.x();
  goal.target_pose.pose.orientation.y = q.y();
  goal.target_pose.pose.orientation.z = q.z();
  goal.target_pose.pose.orientation.w = q.w();

  mtx_.unlock();

  addWaypoint(goal,pause_time,id_waypoint);
}

void Waypoints::addWaypointCallback(const geometry_msgs::PoseStamped &waypoint)
{
  addWaypoint(waypoint);
}

move_base_msgs::MoveBaseGoal Waypoints::getCurrentWaypointGoal()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(getWaypoint(0))
    return getWaypoint(0)->getGoal();
  else
    return move_base_msgs::MoveBaseGoal();
}

int Waypoints::getCurrentWaypointId()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(getWaypoint(0))
    return getWaypoint(0)->getId();
  else
    return -1;
}

double Waypoints::getCurrentWaypointPauseTime()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(getWaypoint(0))
    return getWaypoint(0)->getPauseTime();
  else
    return 0.0;
}

bool Waypoints::getCurrentWaypointMapSaveOption()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(getWaypoint(0))
    return getWaypoint(0)->isSaveMapOnReachOn();
  else
    return false;
}

bool Waypoints::getCurrentWaypointMapLoadOption()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(getWaypoint(0))
    return getWaypoint(0)->isLoadMapOnReachOn();
  else
    return false;
}

std::string Waypoints::getCurrentWaypointMapToLoad()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(getWaypoint(0))
    return getWaypoint(0)->getSelectedMap();
  else
    return "";
}

const std::deque<Navpoint::Ptr> &Waypoints::getWaypointsList()
{
  std::lock_guard<std::mutex> lk(mtx_);
  return list_;
}

void Waypoints::setConnectEnds(const bool& connect)
{
  connect_ends_ = connect;
}

unsigned int Waypoints::assignId()
{
  // Find the max id and add +1
  unsigned int id_max = 0;
  for(unsigned int i = 0; i < list_.size(); i++)
    if(id_max <= list_[i]->getId())
      id_max = list_[i]->getId();
  return id_max + 1;
}

void Waypoints::removeCurrentWaypoint()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(interactive_marker_server_->erase(list_.front()->getName()))
  {
    //cancelGoal();
    ROS_INFO("[Waypoints] Remove current waypoint %i ", list_.front()->getId());
    interactive_marker_server_->applyChanges();
    list_.pop_front();
  }
  cleanupConnections();
  updateConnections();
}

void Waypoints::removeAllWaypoints()
{
  std::lock_guard<std::mutex> lk(mtx_);
  //cancelAllGoals();
  for(unsigned int i=0; i<list_.size(); i++)
  {
    interactive_marker_server_->erase(list_[static_cast<unsigned int>(i)]->getName());
    ROS_INFO("[Waypoints] Remove waypoint %i ", list_[i]->getId());
  }
  list_.clear();
  interactive_marker_server_->applyChanges();
  cleanupConnections();
  updateConnections();
}

void Waypoints::removeWaypoint(const int &id)
{
  std::lock_guard<std::mutex> lk(mtx_);
  int idx_to_remove = -1;
  for(int i=0; i<list_.size(); i++)
    if(list_[i]->getId() == id)
      idx_to_remove = i;
  if(idx_to_remove != -1 && interactive_marker_server_->erase(list_[static_cast<unsigned int>(idx_to_remove)]->getName()))
  {
    //if(idx_to_remove == 0)
    //  cancelGoal();

    ROS_INFO("[Waypoints] Remove waypoint %i ", id);
    interactive_marker_server_->applyChanges();
    list_.erase(list_.begin()+idx_to_remove);
  }
  cleanupConnections();
  updateConnections();
}

void Waypoints::moveToNextWaypoint()
{
  std::lock_guard<std::mutex> lk(mtx_);
  if(!list_.empty())
    std::rotate(list_.begin(), list_.begin() + 1, list_.end());
}

unsigned int Waypoints::getNumberOfWaypoints()
{
  std::lock_guard<std::mutex> lk(mtx_);
  return static_cast<unsigned int>(list_.size());
}

Navpoint* Waypoints::getWaypointById(const int& idx) const
{
  Navpoint* wp = nullptr;
  for(int i=0; i<list_.size(); i++)
    if(list_[i]->getId() == idx)
    {
      wp = list_[i].get();
      break;
    }
  return wp;
}

Navpoint* Waypoints::getWaypoint(const int &list_id) const
{
  if(list_id < 0 || static_cast<size_t>(list_id) >= list_.size())
    return nullptr;
  return list_[static_cast<size_t>(list_id)].get();
}

visualization_msgs::Marker Waypoints::createArrow(const int& id, const std::string& frame)
{
  visualization_msgs::Marker arrow;
  // Arrow is blue
  arrow.color.b = 1.0;
  arrow.color.a = 1.0;
  arrow.scale.x = 0.1;
  arrow.scale.y = 0.2;
  arrow.header.stamp = ros::Time::now();
  arrow.type = visualization_msgs::Marker::ARROW;
  arrow.id = id;
  arrow.frame_locked = 1;
  arrow.pose.orientation.w = 1.0;
  arrow.pose.orientation.x = 0.0;
  arrow.pose.orientation.y = 0.0;
  arrow.pose.orientation.z = 0.0;
  arrow.points.resize(2);
  arrow.header.frame_id = frame;
  arrow.action = visualization_msgs::Marker::MODIFY;
  return arrow;
}

void Waypoints::cleanupConnections()
{
  //ros::Rate rate(1);

  visualization_msgs::MarkerArray connection;
  visualization_msgs::Marker cleanup;
  cleanup.action = visualization_msgs::Marker::DELETEALL;
  cleanup.id = -1;
  cleanup.header.stamp = ros::Time::now();
  connection.markers.push_back(cleanup);
  connections_pub_.publish(connection);

  //rate.sleep();
}

void Waypoints::updateConnections()
{

  visualization_msgs::MarkerArray connection;

  if(list_.size()>1)
  {
    // Create the vertices for the points and lines
    geometry_msgs::Point p;
    for (unsigned int i = 0; i < list_.size(); ++i)
    { 
      // Create the arrow
      if(i<list_.size()-1)
      {
        auto arrow = createArrow(list_[i]->getId()+1,list_[i]->getGoal().target_pose.header.frame_id);

        // Start
        arrow.points[0].x = list_[i]->getGoal().target_pose.pose.position.x;
        arrow.points[0].y = list_[i]->getGoal().target_pose.pose.position.y;
        arrow.points[0].z = list_[i]->getGoal().target_pose.pose.position.z;
        // End
        arrow.points[1].x = list_[i+1]->getGoal().target_pose.pose.position.x;
        arrow.points[1].y = list_[i+1]->getGoal().target_pose.pose.position.y;
        arrow.points[1].z = list_[i+1]->getGoal().target_pose.pose.position.z;
        connection.markers.push_back(arrow);
      }
    }

    if(connect_ends_)
    {

      auto arrow = createArrow(list_.back()->getId()+1,list_.back()->getGoal().target_pose.header.frame_id);

      // Start
      arrow.points[0].x = list_.back()->getGoal().target_pose.pose.position.x;
      arrow.points[0].y = list_.back()->getGoal().target_pose.pose.position.y;
      arrow.points[0].z = list_.back()->getGoal().target_pose.pose.position.z;
      // End
      arrow.points[1].x = list_.front()->getGoal().target_pose.pose.position.x;
      arrow.points[1].y = list_.front()->getGoal().target_pose.pose.position.y;
      arrow.points[1].z = list_.front()->getGoal().target_pose.pose.position.z;
      connection.markers.push_back(arrow);
    }

  }

  connections_pub_.publish(connection);
}
