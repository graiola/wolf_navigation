#include <ros/ros.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <wolf_controller_utils/tools.h>

ros::Publisher  pose_pub;
ros::Subscriber odom_sub;
bool stamped = true;

void odomCallback(const nav_msgs::Odometry &msg) {

  if(stamped)
  {
    geometry_msgs::PoseWithCovarianceStamped out;
    out.header = msg.header;
    out.pose   = msg.pose;
    pose_pub.publish(out);
  }
  else
  {
    geometry_msgs::PoseWithCovariance out;
    out  = msg.pose;
    pose_pub.publish(out);
  }
}

int main(int argc, char *argv[])
{
  // Start node
  ros::init(argc, argv, "odom_to_pose_node");
  ros::NodeHandle nh;

  std::string tf_prefix    = "";
  std::string odom_topic   = "odom";
  std::string pose_topic   = "pose";

  ros::NodeHandle private_nh("~");
  private_nh.getParam("tf_prefix",    tf_prefix);
  private_nh.getParam("odom_topic",   odom_topic);
  private_nh.getParam("pose_topic",   pose_topic);
  private_nh.getParam("stamped",      stamped);

  wolf_controller_utils::fixTFprefix(tf_prefix);

  if(stamped)
    pose_pub = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>(tf_prefix+pose_topic, 1);
  else
    pose_pub = nh.advertise<geometry_msgs::PoseWithCovariance>(tf_prefix+pose_topic, 1);

  odom_sub = nh.subscribe(odom_topic, 1, odomCallback);

  ros::spin();

}
