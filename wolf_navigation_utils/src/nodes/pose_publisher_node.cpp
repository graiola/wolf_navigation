#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <tf2/exceptions.h>
#include <tf2_ros/transform_listener.h>
#include <wolf_controller_utils/tools.h>

static void setDiagonalCovariance(geometry_msgs::PoseWithCovariance& pwc,
                                  double cov_xy, double cov_z,
                                  double cov_roll, double cov_pitch, double cov_yaw)
{
  // Initialize all to 0
  for (double &v : pwc.covariance) v = 0.0;

  // Order: x y z rotX rotY rotZ
  pwc.covariance[0]  = cov_xy;    // x
  pwc.covariance[7]  = cov_xy;    // y
  pwc.covariance[14] = cov_z;     // z
  pwc.covariance[21] = cov_roll;  // roll
  pwc.covariance[28] = cov_pitch; // pitch
  pwc.covariance[35] = cov_yaw;   // yaw
}

int main(int argc, char *argv[])
{
  ros::init(argc, argv, "pose_publisher_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string tf_prefix    = "";
  std::string target_frame = "base_link";
  std::string source_frame = "odom";
  std::string topic_out_pose = "pose";
  std::string topic_out_pwc  = "pose_with_covariance";

  double rate_hz = 10.0;

  // Baseline covariance (tunable)
  double cov_xy = 0.05 * 0.05;     // 5 cm std
  double cov_z  = 0.10 * 0.10;     // 10 cm std
  double cov_r  = 5.0 * M_PI/180.0;  cov_r *= cov_r; // 5 deg std
  double cov_p  = 5.0 * M_PI/180.0;  cov_p *= cov_p; // 5 deg std
  double cov_y  = 10.0 * M_PI/180.0; cov_y *= cov_y; // 10 deg std

  pnh.getParam("tf_prefix",      tf_prefix);
  pnh.getParam("target_frame",   target_frame);
  pnh.getParam("source_frame",   source_frame);
  pnh.getParam("topic_out_pose", topic_out_pose);
  pnh.getParam("topic_out_pwc",  topic_out_pwc);
  pnh.getParam("rate_hz",        rate_hz);

  pnh.getParam("cov_xy", cov_xy);
  pnh.getParam("cov_z",  cov_z);
  pnh.getParam("cov_roll",  cov_r);
  pnh.getParam("cov_pitch", cov_p);
  pnh.getParam("cov_yaw",   cov_y);

  wolf_controller_utils::fixTFprefix(tf_prefix);

  ros::Publisher pose_pub = nh.advertise<geometry_msgs::Pose>(topic_out_pose, 1);
  ros::Publisher pwc_pub  = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>(topic_out_pwc, 1);

  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener(tf_buffer);

  ros::Rate rate(rate_hz);

  while (ros::ok())
  {
    geometry_msgs::Pose pose_msg;
    geometry_msgs::PoseWithCovarianceStamped pwc_msg;

    try
    {
      // Correct direction: source -> target (e.g., odom -> base_link)
      auto t = tf_buffer.lookupTransform(tf_prefix + source_frame,
                                         tf_prefix + target_frame,
                                         ros::Time(0),
                                         ros::Duration(0.2));

      pose_msg.position.x = t.transform.translation.x;
      pose_msg.position.y = t.transform.translation.y;
      pose_msg.position.z = t.transform.translation.z;

      pose_msg.orientation.x = t.transform.rotation.x;
      pose_msg.orientation.y = t.transform.rotation.y;
      pose_msg.orientation.z = t.transform.rotation.z;
      pose_msg.orientation.w = t.transform.rotation.w;

      // Fill PoseWithCovarianceStamped
      pwc_msg.header.stamp = ros::Time::now();
      pwc_msg.header.frame_id = tf_prefix + source_frame; // pose expressed in source_frame
      pwc_msg.pose.pose = pose_msg;
      setDiagonalCovariance(pwc_msg.pose, cov_xy, cov_z, cov_r, cov_p, cov_y);

      pose_pub.publish(pose_msg);
      pwc_pub.publish(pwc_msg);
    }
    catch (tf2::TransformException &ex)
    {
      ROS_WARN_THROTTLE(1.0, "%s", ex.what());
    }

    ros::spinOnce();
    rate.sleep();
  }

  return 0;
}
