#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/filters/passthrough.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <tf2/exceptions.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <cmath>

static float _slope_threshold;

static std::string _base_frame    = "base_footprint";
static std::string _map_frame     = "map";
static std::string _flat_frame    = _base_frame+"_flat";
static std::string _pc_topic_in   = "points";
static std::string _pc_topic_out  = "points_filtered";

static ros::Publisher _filtered_pc_pub;
static tf2_ros::Buffer _tf_buffer;

static sensor_msgs::PointCloud2 _result;
static geometry_msgs::PointStamped _pc_origin;
static geometry_msgs::PointStamped _last_point;
static geometry_msgs::TransformStamped _map_T_base, _map_T_flat, _flat_T_pc, _pc_T_flat;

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
  private_nh.param<float>("slope",       _slope_threshold, 1.0);
  private_nh.getParam("base_frame",      _base_frame);
  private_nh.getParam("pc_topic_in",     _pc_topic_in);
  private_nh.getParam("pc_topic_out",    _pc_topic_out);

  // Set up a publisher for the filtered point cloud
  // and initialize the buffer so we can lookup transforms
  _filtered_pc_pub = nh.advertise<sensor_msgs::PointCloud2>(_pc_topic_out, 1);
  tf2_ros::TransformListener tf_listener(_tf_buffer);
  tf2_ros::TransformBroadcaster tf_broadcaster;

  // Subscribe to the original point cloud topic
  ros::Subscriber original_pc_sub = nh.subscribe(_pc_topic_in, 1, &filter_pc);

  ros::Rate rate(10.0);
  while (ros::ok())
  {

    try
    {
      // Get the original map -> base_link transform
      _map_T_base = _tf_buffer.lookupTransform(_map_frame, _base_frame, ros::Time(0));

      // Define the new transform
      _map_T_flat.header.stamp = ros::Time::now();
      _map_T_flat.header.frame_id = _map_frame;
      _map_T_flat.child_frame_id  = _flat_frame;

      // Remove the roll and pitch from the original map -> base_link transform.
      // We only want to keep the yaw since this is in the xy plane, which is the
      // plane of the costmap for move_base
      tf2::Quaternion q, q0;
      tf2::fromMsg(_map_T_base.transform.rotation, q);
      tf2::Matrix3x3 m(q);
      double roll, pitch, yaw;
      m.getRPY(roll, pitch, yaw);
      q0.setRPY(0, 0, yaw);

      // Apply the quaternion that only contains the yaw to the new transform
      _map_T_flat.transform.rotation = tf2::toMsg(q0);

      // Copy the position of base_link over to the new transform, removing
      // the height of the base link since move_base's costmap has a height of 0
      _map_T_flat.transform.translation.x = _map_T_base.transform.translation.x;
      _map_T_flat.transform.translation.y = _map_T_base.transform.translation.y;
      _map_T_flat.transform.translation.z = 0.0;

      tf_broadcaster.sendTransform(_map_T_flat);

      rate.sleep();

    }
    catch (tf2::TransformException &ex)
    {
      // Otherwise keep going. This is necessary if we don't have the map available at the beginning, for
      // example when we are using ACML for localization (i.e. to create the map)
      ROS_WARN("%s",ex.what());
      ros::Duration(1.0).sleep();
    }

    ros::spinOnce();
  }
}

void filter_pc(const sensor_msgs::PointCloud2::ConstPtr & pc)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr body(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr publishBody(new pcl::PointCloud<pcl::PointXYZ>);

  try
  {
    // Find the transform between the real and fake sensor frame,
    // and then apply this transformation to the original point cloud
    // so that we have point cloud data in the fake sensor frame
    _flat_T_pc  = _tf_buffer.lookupTransform(_flat_frame, pc->header.frame_id,  ros::Time(0), ros::Duration(5.0));
    _pc_T_flat  = _tf_buffer.lookupTransform(pc->header.frame_id, _flat_frame,  ros::Time(0), ros::Duration(5.0));
  }
  catch (tf2::TransformException &ex)
  {
    // Otherwise keep going. This is necessary if we don't have the map available at the beginning, for
    // example when we are using ACML for localization (i.e. to create the map)
    ROS_WARN("%s",ex.what());
  }

  tf2::doTransform(*pc, _result, _flat_T_pc);

  // Filter the point cloud data.
  // If a point's slope in the point cloud is less than the slope_threshold
  // (the slope is calculated relative to a point's neighbor in the point cloud),
  // we "delete" this point so that move_base doesn't interpret it as an obstacle.
  // We need to do this since move_base is 2D and our world is 3D
  // with varying terrain height
  pcl::fromROSMsg(_result, *body);
  pcl::fromROSMsg(_result, *publishBody);
  for (size_t x = 0; x < body->width; ++x)
  {
    _last_point.point.x = 0;
    _last_point.point.y = 0;
    _last_point.point.z = 0;
    for (size_t y = 0; y < body->height; ++y)
    {
      pcl::PointXYZ actual_point = body->at(x,y);
      float diff_z = actual_point.z - _last_point.point.z;
      float diff_position = sqrt( pow(actual_point.x - _last_point.point.x, 2) + pow(actual_point.y - _last_point.point.y, 2));
      if (abs(diff_position) < .0001)
      {
        continue;
      }

      float slope = diff_z / diff_position;
      _last_point.point.x = actual_point.x;
      _last_point.point.y = actual_point.y;
      _last_point.point.z = actual_point.z;
      if (slope == NAN || slope == INFINITY)
      {
        continue;
      }
      else if (slope < _slope_threshold && slope > -_slope_threshold)
      {
        // Setting the point's x and y to infinity makes move_base think
        // there's no obstacle at this location
        actual_point.x = INFINITY;
        actual_point.y = INFINITY;
        actual_point.z = 0.0;
        publishBody->at(x,y) = actual_point;
      }
      else if (body->width < body->height)
      {
        break;
      }
    }
  }
  // Publish the filtered point cloud so move_base can use it
  pcl::toROSMsg(*publishBody, _result);
  _result.header.frame_id = _flat_frame;
  _filtered_pc_pub.publish(_result);
  //auto pub = _result;
  //tf2::doTransform(_result, pub, _pc_T_flat);
  //pub.header.frame_id = pc->header.frame_id;
  //_filtered_pc_pub.publish(pub);

};
