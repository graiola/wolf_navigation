#ifndef WOLF_NAVIGATION_UTILS_COMMON_H
#define WOLF_NAVIGATION_UTILS_COMMON_H

#define TOL 0.01

#include <move_base_msgs/MoveBaseGoal.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2/utils.h>

inline static geometry_msgs::Quaternion normalize(const geometry_msgs::Quaternion& q)
{
  geometry_msgs::Quaternion q_normalized;
  double norm = sqrt(q.x * q.x +q.y * q.y + q.z * q.z + q.w * q.w);
  q_normalized.x = q.x/norm;
  q_normalized.y = q.y/norm;
  q_normalized.z = q.z/norm;
  q_normalized.w = q.w/norm;
  return q_normalized;
}

inline static double dist(const geometry_msgs::Point& one,
                          const geometry_msgs::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist;
}

inline static double dist(const move_base_msgs::MoveBaseGoal& one,
                          const move_base_msgs::MoveBaseGoal& two)
{
  return dist(one.target_pose.pose.position,two.target_pose.pose.position);
}

inline static bool operator==(const geometry_msgs::Point& one,
                              const geometry_msgs::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < TOL;
}

inline static bool operator==(const move_base_msgs::MoveBaseGoal& one,
                              const move_base_msgs::MoveBaseGoal& two)
{
  return (one.target_pose.pose.position == two.target_pose.pose.position);
}

inline double getGoalYaw(const move_base_msgs::MoveBaseGoal& goal)
{
  tf2::Quaternion q;
  tf2::fromMsg(goal.target_pose.pose.orientation,q);
  tf2::Matrix3x3 mat(q);
  tf2Scalar roll, pitch, yaw;
  mat.getEulerYPR(yaw,pitch,roll);
  return yaw;
}

inline double getPoseYaw(const geometry_msgs::Pose& pose)
{
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation,q);
  tf2::Matrix3x3 mat(q);
  tf2Scalar roll, pitch, yaw;
  mat.getEulerYPR(yaw,pitch,roll);
  return yaw;
}

inline void yawToPose(const double& yaw, geometry_msgs::Pose& pose)
{
  tf2::Quaternion q;
  q.setRPY(0.0,0.0,yaw);
  pose.orientation.w = q.w();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
}

#endif
