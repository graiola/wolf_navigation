#ifndef WOLF_NAVIGATION_UTILS_COMMON_H
#define WOLF_NAVIGATION_UTILS_COMMON_H

#define TOL 0.01
#define RADIUS_OF_EARTH 6378100.0 // [m]
#define RAD(x) (M_PI/180.0 * x)
#define DEG(x) (180.0/M_PI * x)

#include <move_base_msgs/MoveBaseGoal.h>
#include <mbf_msgs/MoveBaseGoal.h>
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

inline static double dist(const mbf_msgs::MoveBaseGoal& one,
                          const mbf_msgs::MoveBaseGoal& two)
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

inline double getGoalYaw(const mbf_msgs::MoveBaseGoal& goal)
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

// distance between two GPS points
inline double gpsDist(double lat1, double lat2, double lon1, double lon2,
                      double alt1, double alt2, bool horizontal = true)
{
  double lat1_rad = RAD(lat1);
  double lat2_rad = RAD(lat2);
  double lon1_rad = RAD(lon1);
  double lon2_rad = RAD(lon2);

  double dLat = lat2_rad - lat1_rad;
  double dLon = lon2_rad - lon1_rad;

  double a = sin(0.5*dLat)*sin(0.5*dLat) + sin(0.5*dLon)*sin(0.5*dLon) * cos(lat1_rad) * cos(lat2_rad);
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0-a));
  double ground_dist = 6371 * 1000 * c;

  if(horizontal)
    return ground_dist;

  return sqrt(ground_dist*ground_dist + (alt2-alt1)*(alt2-alt1));
}

// wrap a longitude value around to always have a value in the range
inline double wrapValidLongitude(double lon)
{
   return (fmod((lon + 180.0), 360.0) - 180.0);
}

/*
extrapolate latitude/longitude given a heading and distance
thanks to http://www.movable-type.co.uk/scripts/latlong.html
*/
inline void gpsNewPos(double lat, double lon, double bearing, double distance, double& newlat, double& newlon)
{

  double lat1 = RAD(lat);
  double lon1 = RAD(lon);
  double brng = RAD(bearing);
  double dr = distance/RADIUS_OF_EARTH;

  double lat2 = asin(sin(lat1)*cos(dr) +
                cos(lat1)*sin(dr)*cos(brng));
  double lon2 = lon1 + atan2(sin(brng)*sin(dr)*cos(lat1),
                       cos(dr)-sin(lat1)*sin(lat2));

  newlat = DEG(lat2);
  newlon = wrapValidLongitude(DEG(lon2));
}

// return new lat/lon after moving east/north by the given number of meters
inline void gpsOffset(double lat, double lon, double east, double north, double& newlat, double& newlon)
{
  double bearing = DEG(atan2(east, north));
  double distance = sqrt(east*east + north*north);
  gpsNewPos(lat, lon, bearing, distance, newlat, newlon);
}

#endif
