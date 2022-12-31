#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/filters/passthrough.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl_ros/transforms.h>
#include <tf2/exceptions.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <cmath>

float flat_height;
float slope_threshold;

std::string flat_frame    = "map";
std::string new_frame     = "base_footprint";
std::string pc_topic_in   = "points";
std::string pc_topic_out  = "points_filtered";

ros::Publisher filtered_pc_pub;
tf2_ros::Buffer tf_buffer;

sensor_msgs::PointCloud2 result;

geometry_msgs::PointStamped origin;
geometry_msgs::TransformStamped flat_T_pc, pc_T_flat, new_T_pc;

geometry_msgs::PointStamped flat_origin;
geometry_msgs::PointStamped last_point;

// The callback method for the subscriber.
// Receives the original point cloud data, filters it, and then
// publishes this filtered point cloud to a new topic
void filter_pc(const sensor_msgs::PointCloud2::ConstPtr & pc);

int main(int argc, char *argv[])
{
  // Start node
  ros::init(argc, argv, "slope_filter_node");
  ros::NodeHandle nh;

  // Set up parameters.
  // The slope parameter is the upper bound of a height to distance ratio that determines
  // whether a point in a point cloud at a certain location is an obstacle or not
  ros::NodeHandle private_nh("~");
  private_nh.param<float>("flat_height", flat_height,   -0.25);
  private_nh.param<float>("slope",       slope_threshold, 1.0);
  private_nh.getParam("flat_frame",      flat_frame);
  private_nh.getParam("new_frame",       new_frame);
  private_nh.getParam("pc_topic_in",     pc_topic_in);
  private_nh.getParam("pc_topic_out",    pc_topic_out);

  // Set up a publisher for the filtered point cloud
  // and initialize the buffer so we can lookup transforms
  filtered_pc_pub = nh.advertise<sensor_msgs::PointCloud2>(pc_topic_out, 1);
  tf2_ros::TransformListener tf_listener(tf_buffer);

  // Subscribe to the original point cloud topic
  ros::Subscriber original_pc_sub = nh.subscribe(pc_topic_in, 1, &filter_pc);

  // Start listening for data and trigger the callback when possible
  ros::spin();
}

void filter_pc(const sensor_msgs::PointCloud2::ConstPtr & pc)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr body(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr publish_body(new pcl::PointCloud<pcl::PointXYZ>);

  try
  {
    // Find the transform between the real and fake sensor frame,
    // and then apply this transformation to the original point cloud
    // so that we have point cloud data in the fake sensor frame
    flat_T_pc = tf_buffer.lookupTransform(flat_frame, pc->header.frame_id, ros::Time(0), ros::Duration(5.0));

    pc_T_flat = tf_buffer.lookupTransform(pc->header.frame_id, flat_frame, ros::Time(0), ros::Duration(5.0));

    new_T_pc = tf_buffer.lookupTransform(new_frame, pc->header.frame_id, ros::Time(0), ros::Duration(5.0));
  }
  catch (tf2::TransformException &ex)
  {
    // Otherwise keep going. This is necessary if we don't have the map available at the beginning, for
    // example when we are using ACML for localization (i.e. to create the map)
    ROS_WARN("%s",ex.what());
  }

  flat_origin.point.x = 0;
  flat_origin.point.y = 0;
  flat_origin.point.z = flat_height;
  flat_origin.header  = pc_T_flat.header;
  tf2::doTransform(flat_origin, origin, pc_T_flat); // flat_origin point expressed in pointcloud frame
  //pcl_ros::transformPointCloud(new_frame,*pc, result, tf_buffer);
  tf2::doTransform(*pc, result, new_T_pc);


  // Filter the point cloud data.
  // If a point's slope in the point cloud is less than the slope_threshold
  // (the slope is calculated relative to a point's neighbor in the point cloud),
  // we "delete" this point so that move_base doesn't interpret it as an obstacle.
  // We need to do this since move_base is 2D and our world is 3D
  // with varying terrain height
  pcl::fromROSMsg(result, *body);
  pcl::fromROSMsg(result, *publish_body);
  for (size_t x = 0; x < body->width; ++x)
  {
    last_point.point.x = 0;
    last_point.point.y = 0;
    last_point.point.z = 0;
    for (size_t y = 0; y < body->height; ++y)
    {
      pcl::PointXYZ actual_point = body->at(x,y);
      float diff_z = actual_point.z - last_point.point.z;
      float diff_position = std::sqrt( std::pow(actual_point.x - last_point.point.x, 2) + std::pow(actual_point.y - last_point.point.y, 2) );
      //float diff_z = actual_point.x - last_point.point.x;
      //float diff_position = std::sqrt( std::pow(actual_point.z - last_point.point.z, 2) + std::pow(actual_point.y - last_point.point.y, 2) );
      if (std::abs(diff_position) < .0001)
      {
        continue;
      }

      float slope = diff_z / diff_position;
      last_point.point.x = actual_point.x;
      last_point.point.y = actual_point.y;
      last_point.point.z = actual_point.z;
      if (slope == NAN || slope == INFINITY || slope == -INFINITY)
      {
        continue;
      }
      else if (slope <= slope_threshold && slope >= -slope_threshold)
      {
        // Setting the point's x and y to infinity makes move_base think
        // there's no obstacle at this location
        actual_point.x = INFINITY;
        actual_point.y = INFINITY;
        actual_point.z = origin.point.z;
        publish_body->at(x,y) = actual_point;
      }
      else
      {
        continue;
      }
    }
  }
  // Publish the filtered point cloud so move_base can use it
  pcl::toROSMsg(*publish_body, result);
  result.header.frame_id = new_frame;
  filtered_pc_pub.publish(result);
};
