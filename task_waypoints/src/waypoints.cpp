#include "task_waypoints/waypoints.h"


Waypoints::Waypoints(const std::string& waypoints_topic)
{
  interactive_marker_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>("waypoints");
  add_waypoint_sub_ = nh_.subscribe(waypoints_topic, 1000, &Waypoints::addWaypointCallback, this);
  connections_pub_  = nh_.advertise<visualization_msgs::MarkerArray>("waypoint_connections", 10);
}

void Waypoints::addWaypoint(const move_base_msgs::MoveBaseGoal& goal, const unsigned int& id, const double& pause_time)
{
  std::lock_guard<std::mutex> lk(mtx_);

  // check if id exists
  for(int i=0; i<list_.size(); i++)
    if(list_[i]->getId() == id)
    {
      ROS_WARN("Waypoint %i already exists! Please remove the waypoint before adding a new one with the same id", id);
      return;
    }

  double yaw = getGoalYaw(goal);

  ROS_INFO("Add waypoint %i -> [x: %f, y: %f, z: %f, yaw: %f]",
           id,goal.target_pose.pose.position.x,goal.target_pose.pose.position.y,goal.target_pose.pose.position.z,yaw);

  list_.push_back(std::make_shared<Navpoint>(id,goal,interactive_marker_server_));

  // Visualize waypoint
  interactive_marker_server_->insert(list_.back()->getInteractiveMarker());
  list_.back()->createDeleteMenuEntry(boost::bind(&Waypoints::removeWaypoint,this,list_.back()->getId()));
  list_.back()->createTimerMenuEntry();
  list_.back()->setPauseTime(pause_time);
  list_.back()->updateLines(boost::bind(&Waypoints::updateLines,this));
  interactive_marker_server_->setCallback(list_.back()->getName(),boost::bind(&Navpoint::updateGoal,list_.back(),_1));

  interactive_marker_server_->applyChanges();

  updateLines();
}

void Waypoints::addWaypoint(const move_base_msgs::MoveBaseGoal& goal, const double &pause_time)
{
  mtx_.lock();
  unsigned int id = assignId();
  mtx_.unlock();

  addWaypoint(goal,id,pause_time);
}

void Waypoints::addWaypoint(const geometry_msgs::TransformStamped& transform, const double& pause_time)
{
  move_base_msgs::MoveBaseGoal goal;
  // fill in the navigation goal message
  goal.target_pose.header.frame_id    = transform.header.frame_id;
  goal.target_pose.header.stamp       = transform.header.stamp;
  goal.target_pose.pose.position.x    = transform.transform.translation.x;
  goal.target_pose.pose.position.y    = transform.transform.translation.y;
  goal.target_pose.pose.position.z    = 0.0;
  goal.target_pose.pose.orientation.x = transform.transform.rotation.x;
  goal.target_pose.pose.orientation.y = transform.transform.rotation.y;
  goal.target_pose.pose.orientation.z = transform.transform.rotation.z;
  goal.target_pose.pose.orientation.w = transform.transform.rotation.w;
  addWaypoint(goal,pause_time);
}

void Waypoints::addWaypoint(const geometry_msgs::PoseStamped& pose, const double& pause_time)
{
  move_base_msgs::MoveBaseGoal goal;
  // fill in the navigation goal message
  goal.target_pose.header.frame_id    = pose.header.frame_id;
  goal.target_pose.header.stamp       = pose.header.stamp;
  goal.target_pose.pose.position.x    = pose.pose.position.x;
  goal.target_pose.pose.position.y    = pose.pose.position.y;
  goal.target_pose.pose.position.z    = 0.0;
  goal.target_pose.pose.orientation.x = pose.pose.orientation.x;
  goal.target_pose.pose.orientation.y = pose.pose.orientation.y;
  goal.target_pose.pose.orientation.z = pose.pose.orientation.z;
  goal.target_pose.pose.orientation.w = pose.pose.orientation.w;
  addWaypoint(goal,pause_time);
}

void Waypoints::addWaypoint(const geometry_msgs::PointStamped& point, const double& pause_time)
{
  mtx_.lock();

  unsigned int id_waypoint = assignId();

  move_base_msgs::MoveBaseGoal goal;
  // fill in the navigation goal message
  goal.target_pose.header.frame_id = point.header.frame_id;
  goal.target_pose.header.stamp    = point.header.stamp;
  goal.target_pose.pose.position.x = point.point.x;
  goal.target_pose.pose.position.y = point.point.y;
  goal.target_pose.pose.position.z = 0.0;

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

  addWaypoint(goal,pause_time);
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

const std::deque<Navpoint::Ptr> &Waypoints::getWaypointsList()
{
  std::lock_guard<std::mutex> lk(mtx_);
  return list_;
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
    ROS_INFO("Remove current waypoint %i ", list_.front()->getId());
    interactive_marker_server_->applyChanges();
    list_.pop_front();
  }
  updateLines();
}

void Waypoints::removeAllWaypoints()
{
  std::lock_guard<std::mutex> lk(mtx_);
  //cancelAllGoals();
  for(unsigned int i=0; i<list_.size(); i++)
  {
    interactive_marker_server_->erase(list_[static_cast<unsigned int>(i)]->getName());
    ROS_INFO("Remove waypoint %i ", list_[i]->getId());
  }
  list_.clear();
  interactive_marker_server_->applyChanges();
  updateLines();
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

    ROS_INFO("Remove waypoint %i ", id);
    interactive_marker_server_->applyChanges();
    list_.erase(list_.begin()+idx_to_remove);
  }
  updateLines();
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

Navpoint* Waypoints::getWaypoint(const int &idx) const
{
  if(list_[idx])
    return list_[idx].get();
  else
    return nullptr;
}

void Waypoints::updateLines()
{

  visualization_msgs::MarkerArray connection;

  visualization_msgs::Marker cleanup;

  //visualization_msgs::Marker line_strip;
  //// Line strip is blue
  //line_strip.color.b = 1.0;
  //line_strip.color.a = 1.0;
  //line_strip.scale.x = 0.1;
  //line_strip.header.stamp = ros::Time::now();
  //line_strip.type = visualization_msgs::Marker::LINE_STRIP;
  //line_strip.id = 0;
  //line_strip.frame_locked = 1;
  //line_strip.pose.orientation.w = 1.0;
  //line_strip.pose.orientation.x = 0.0;
  //line_strip.pose.orientation.y = 0.0;
  //line_strip.pose.orientation.z = 0.0;

  // Clean first
  cleanup.action = visualization_msgs::Marker::DELETEALL;
  cleanup.id = -1;
  connection.markers.push_back(cleanup);

  if(list_.size()>1)
  {
    //line_strip.header.frame_id = list_[0]->getGoal().target_pose.header.frame_id;
    //line_strip.action = visualization_msgs::Marker::ADD;

    // Create the vertices for the points and lines
    geometry_msgs::Point p;
    for (unsigned int i = 0; i < list_.size(); ++i)
    { 
      // Create the line strip
      //p.x = list_[i]->getGoal().target_pose.pose.position.x;
      //p.y = list_[i]->getGoal().target_pose.pose.position.y;
      //p.z = 0;
      //line_strip.points.push_back(p);

      // Create the arrow
      if(i<list_.size()-1)
      {
        visualization_msgs::Marker arrow;
        // Arrow is blue
        arrow.color.b = 1.0;
        arrow.color.a = 1.0;
        arrow.scale.x = 0.1;
        arrow.scale.y = 0.2;
        arrow.header.stamp = ros::Time::now();
        arrow.type = visualization_msgs::Marker::ARROW;
        arrow.id = list_[i]->getId()+1;
        arrow.frame_locked = 1;
        arrow.pose.orientation.w = 1.0;
        arrow.pose.orientation.x = 0.0;
        arrow.pose.orientation.y = 0.0;
        arrow.pose.orientation.z = 0.0;
        arrow.points.resize(2);
        arrow.header.frame_id = list_[i]->getGoal().target_pose.header.frame_id;
        arrow.action = visualization_msgs::Marker::MODIFY;

        // Start
        arrow.points[0].x = list_[i]->getGoal().target_pose.pose.position.x;
        arrow.points[0].y = list_[i]->getGoal().target_pose.pose.position.y;
        // End
        arrow.points[1].x = list_[i+1]->getGoal().target_pose.pose.position.x;
        arrow.points[1].y = list_[i+1]->getGoal().target_pose.pose.position.y;
        connection.markers.push_back(arrow);
      }
    }
  }
  //else
  //{
  //  line_strip.action = visualization_msgs::Marker::DELETE;
  //}

  //connection.markers.push_back(line_strip);

  connections_pub_.publish(connection);
}
