#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <tf2/exceptions.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <wolf_controller_utils/tools.h>

int main(int argc, char *argv[])
{
  // Start node
  ros::init(argc, argv, "pose_publisher_node");
  ros::NodeHandle nh;

  std::string tf_prefix    = "";
  std::string target_frame = "base_link";
  std::string source_frame = "map";
  std::string topic_out    = "pose";

  ros::NodeHandle private_nh("~");
  private_nh.getParam("tf_prefix",      tf_prefix);
  private_nh.getParam("target_frame",   target_frame);
  private_nh.getParam("source_frame",   source_frame);
  private_nh.getParam("topic_out",      topic_out);

  wolf_controller_utils::fixTFprefix(tf_prefix);

  auto pose_pub = nh.advertise<geometry_msgs::Pose>(topic_out, 1);
  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener(tf_buffer);

  ros::Rate rate(10);

  geometry_msgs::Pose p;

  while(ros::ok())
  {
    try
    {
      auto t = tf_buffer.lookupTransform(tf_prefix+target_frame, tf_prefix+source_frame, ros::Time(0), ros::Duration(5.0));

      p.position.x = t.transform.translation.x;
      p.position.y = t.transform.translation.y;
      p.position.z = t.transform.translation.z;

      p.orientation.x = t.transform.rotation.x;
      p.orientation.y = t.transform.rotation.y;
      p.orientation.z = t.transform.rotation.z;
      p.orientation.w = t.transform.rotation.w;
    }
    catch (tf2::TransformException &ex)
    {
      ROS_WARN("%s",ex.what());
    }

    pose_pub.publish(p);

    rate.sleep();

    ros::spinOnce();
  }

}
