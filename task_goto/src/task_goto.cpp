#include "task_goto/task_goto.h"
#include <task_interface/task_manager.h>
#include <cmath>

using namespace task_interface;
using namespace wolf_navigation_utils;

namespace task_goto
{

#define MAX_RADIUS 5.0 // [m]
#define MIN_RADIUS 0.0 // [m]

void TaskGoto::init(const ros::NodeHandle& nh, unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{
  Task::init(nh,priority,task_manager,task_name);

  std::string gps_topic = "gps/fix";
  nh_.getParam("gps_topic", gps_topic);

  acceptance_radius_ = MIN_RADIUS;
  autostart_on_goal_ = false;
  nh_.param("autostart_on_goal", autostart_on_goal_, autostart_on_goal_);
  goal_available_ = false;

  #ifdef RT_GUI
  if(spawn_interface_)
    rt_gui::RtGuiClient::getIstance().addDouble(getTaskName(),std::string("Acceptance radius"),MIN_RADIUS,MAX_RADIUS,acceptance_radius_,boost::bind(&TaskGoto::setAcceptanceRadius,this,_1));
  #endif

  gps_map_converter_ = std::make_shared<GpsMapConverter>(nh_);
  gps_map_converter_->init(tf_prefix_,gps_topic,MAP_FRAME,UTM_FRAME);

  // Add ROS services, publishers and subscribers
  set_acceptance_radius_srv_  = nh_.advertiseService("set_acceptance_radius",  &TaskGoto::setAcceptanceRadiusCB, this);
  set_goal_srv_ = nh_.advertiseService("set_goal", &TaskGoto::setGoalCB, this);

  pose_sub_ = nh_.subscribe("pose", 1, &TaskGoto::poseCallback, this);
  gps_sub_  = nh_.subscribe("gps", 1, &TaskGoto::gpsCallback, this);
}

TaskGoto::~TaskGoto()
{
}

void TaskGoto::onIdle()
{
}

void TaskGoto::onPaused()
{
}

void TaskGoto::onRunning()
{
  if (task_manager_->isGoalReached())
    setTrigger(Task::FINISHED);
  else if(task_manager_->isGoalAborted())
    setTrigger(Task::IDLE);
}

void TaskGoto::onFinished()
{
}

void TaskGoto::entryIdle()
{
}

void TaskGoto::entryPaused()
{
}

void TaskGoto::entryRunning()
{
}

void TaskGoto::entryFinished()
{
}

bool TaskGoto::canStart(std::string& reason) const
{
  if (!goal_available_)
  {
    reason = "GOTO goal not set";
    return false;
  }
  return true;
}

void TaskGoto::onResetCommand()
{
  goal_available_ = false;
  pause_time_ = 0.0;
}

bool TaskGoto::setAcceptanceRadius(double radius)
{
  if(radius >= MIN_RADIUS && radius <= MAX_RADIUS)
  {
    acceptance_radius_ = radius;
    return true;
  }
  else
    return false;
}

bool TaskGoto::setAcceptanceRadiusCB(wolf_msgs::Float32Request &req, wolf_msgs::Float32Response &res)
{
  res.success = setAcceptanceRadius(req.data);
  return res.success;
}

bool TaskGoto::hasValidPose(const geometry_msgs::PoseStamped& pose, std::string& reason) const
{
  if (pose.header.frame_id.empty())
  {
    reason = "Pose frame_id is empty";
    return false;
  }

  const auto& p = pose.pose.position;
  const auto& q = pose.pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
  {
    reason = "Pose contains non-finite values";
    return false;
  }

  return true;
}

bool TaskGoto::setGoal(const geometry_msgs::PoseStamped& pose, std::string& reason, bool autostart)
{
  if (!hasValidPose(pose, reason))
  {
    return false;
  }

  goal_.target_pose = pose;
  pause_time_ = 0.0;
  goal_available_ = true;

  if (autostart)
  {
    setTrigger(Task::RUNNING);
    reason = "GOTO goal accepted and started";
  }
  else
  {
    reason = "GOTO goal accepted";
  }

  return true;
}

bool TaskGoto::setGoalCB(wolf_msgs::SetPoseStampedRequest& req, wolf_msgs::SetPoseStampedResponse& res)
{
  res.success = setGoal(req.pose, res.message, false);
  return true;
}

void TaskGoto::poseCallback(const geometry_msgs::PoseStamped& pose)
{
  std::string reason;
  if (!setGoal(pose, reason, autostart_on_goal_))
  {
    ROS_WARN_STREAM("[TaskGoto] Rejected pose goal: " << reason);
  }
}

void TaskGoto::gpsCallback(const sensor_msgs::NavSatFix& gps)
{
  if(gps_map_converter_->isGpsEnabled())
  {
    geometry_msgs::PoseStamped target_pose;
    target_pose.header = gps.header;
    // Note: overwrite the frame_id with map
    target_pose.header.frame_id = tf_prefix_+MAP_FRAME;

    // Get current robot pose wrt map
    auto map_T_robot = getRobotPose();

    // Get target pose wrt map
    gps_map_converter_->gpsToMap(gps.latitude,gps.longitude,0.0,target_pose.pose);

    // Compute the heading angle
    double yaw = std::atan2(target_pose.pose.position.y-map_T_robot.transform.translation.y,
                            target_pose.pose.position.x-map_T_robot.transform.translation.x);
    tf2::Quaternion q;
    q.setRPY( 0., 0., yaw );
    target_pose.pose.orientation.x = q.x();
    target_pose.pose.orientation.y = q.y();
    target_pose.pose.orientation.z = q.z();
    target_pose.pose.orientation.w = q.w();
    std::string reason;
    if (!setGoal(target_pose, reason, autostart_on_goal_))
    {
      ROS_WARN_STREAM("[TaskGoto] Rejected GPS goal: " << reason);
    }
  }
  else
    ROS_ERROR_ONCE("[TaskGoto] Gps is not enabled");
}

bool TaskGoto::checkAcceptanceRadius(const geometry_msgs::Pose& pose)
{
  if(dist(pose.position,goal_.target_pose.pose.position) >= acceptance_radius_)
    return true;
  else
    return false;
}

}  // namespace
