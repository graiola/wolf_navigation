#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/common/common.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <wolf_controller_utils/tools.h>
#include <cmath>

static std::string _tf_prefix = "";
static std::string _stabilized_frame = "base_stabilized";
static std::string _footprint_frame = "base_footprint";
static std::string _flat_frame = "base_flattened";
static double _min_slope_angle = -45.0; // Default minimum slope angle in degrees
static double _max_slope_angle = 45.0; // Default maximum slope angle in degrees
static double _min_height = 0.1; // Default minimum height in meters
static double _max_height = 10.0; // Default maximum height in meters
static std::string _input_cloud_topic = "input_cloud"; // Default input point cloud topic
static std::string _output_cloud_topic = "filtered_cloud"; // Default output filtered point cloud topic
static std::string _map_frame = "map";

static ros::Publisher filtered_pub;
static tf2_ros::Buffer tf_buffer;
static std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

static geometry_msgs::TransformStamped _map_T_flattened;

void filterPointCloud(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  // Transform the point cloud to the desired frame
  geometry_msgs::TransformStamped stabilized_T_cloud;
  geometry_msgs::TransformStamped footprint_T_stabilized;
  geometry_msgs::TransformStamped map_T_stabilized;

  try {
    stabilized_T_cloud = tf_buffer.lookupTransform(_stabilized_frame, msg->header.frame_id, ros::Time(0));
    footprint_T_stabilized  = tf_buffer.lookupTransform(_footprint_frame, _stabilized_frame, ros::Time(0));
    map_T_stabilized = tf_buffer.lookupTransform(_map_frame, _stabilized_frame, ros::Time(0));
  }
  catch (tf2::TransformException& ex) {
    ROS_WARN("Failed to lookup transform: %s", ex.what());
    return;
  }

  ros::Time t = ros::Time::now();
  if(_map_T_flattened.header.stamp != t)
  {
    _map_T_flattened.header.stamp = ros::Time::now();
    _map_T_flattened.header.frame_id = _map_frame;
    _map_T_flattened.child_frame_id = _flat_frame;
    _map_T_flattened.transform = map_T_stabilized.transform;
    _map_T_flattened.transform.translation.z = footprint_T_stabilized.transform.translation.z;

    tf_broadcaster->sendTransform(_map_T_flattened);
  }

  sensor_msgs::PointCloud2 transformed_msg;
  tf2::doTransform(*msg, transformed_msg, stabilized_T_cloud);

  // Convert transformed message to PCL point cloud
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(transformed_msg, *cloud);

  // Filter point cloud based on slope angle
  pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  filtered_cloud->header = cloud->header;

  for (size_t i = 0; i < cloud->size(); ++i) {

    pcl::PointXYZ current_point = cloud->at(i);

    // Original height
    double height = current_point.z;

    // Set z-coordinate to zero to flatten the point cloud
    float offset = std::abs(static_cast<float>(footprint_T_stabilized.transform.translation.z - map_T_stabilized.transform.translation.z));

    current_point.z += offset;

    // Skip the first and last points
    if (i == 0 || i == cloud->size() - 1) {
      filtered_cloud->push_back(current_point);
      continue;
    }

    pcl::PointXYZ prev_point    = cloud->at(i - 1);
    pcl::PointXYZ next_point    = cloud->at(i + 1);

    prev_point.z    += offset;
    next_point.z    += offset;

    // Calculate the slope angle between neighboring points
    double dx1 = current_point.x - prev_point.x;
    double dy1 = current_point.y - prev_point.y;
    double dz1 = current_point.z - prev_point.z;

    double dx2 = next_point.x - current_point.x;
    double dy2 = next_point.y - current_point.y;
    double dz2 = next_point.z - current_point.z;

    double dot_product = dx1 * dx2 + dy1 * dy2 + dz1 * dz2;
    double magnitude1 = sqrt(dx1 * dx1 + dy1 * dy1 + dz1 * dz1);
    double magnitude2 = sqrt(dx2 * dx2 + dy2 * dy2 + dz2 * dz2);

    double cos_angle = dot_product / (magnitude1 * magnitude2);
    double angle = acos(cos_angle) * 180.0 / M_PI; // Convert to degrees
    // NOTE: The angle should be 0 when the vectors overlap and pi/2 when they are at 90 degrees to each other.

    // Check if the angle and height is within the specified range
    if ( (angle > _max_slope_angle || angle < _min_slope_angle) && height >= _min_height && height <= _max_height)
      filtered_cloud->push_back(current_point);
  }

  // Convert filtered point cloud to ROS message and publish
  sensor_msgs::PointCloud2 filtered_msg;
  pcl::toROSMsg(*filtered_cloud, filtered_msg);
  filtered_msg.header = msg->header;
  filtered_msg.header.frame_id = _flat_frame;
  filtered_pub.publish(filtered_msg);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "slope_filter_node");
  ros::NodeHandle private_nh("~"), nh;

  // Retrieve parameters from ROS parameter server
  private_nh.getParam("tf_prefix", _tf_prefix);
  private_nh.getParam("stabilized_frame", _stabilized_frame);
  private_nh.getParam("flat_frame", _flat_frame);
  private_nh.getParam("footprint_frame", _footprint_frame);
  private_nh.getParam("map_frame", _map_frame);
  private_nh.getParam("min_slope_angle", _min_slope_angle);
  private_nh.getParam("max_slope_angle", _max_slope_angle);
  private_nh.getParam("min_height", _min_height);
  private_nh.getParam("max_height", _max_height);
  private_nh.getParam("input_cloud_topic", _input_cloud_topic);
  private_nh.getParam("output_cloud_topic", _output_cloud_topic);

  wolf_controller_utils::fixTFprefix(_tf_prefix);

  _stabilized_frame = _tf_prefix + _stabilized_frame;
  _footprint_frame  = _tf_prefix + _footprint_frame;
  _map_frame = _tf_prefix + _map_frame;
  _flat_frame = _tf_prefix + _flat_frame;

  // Define ROS publisher for the filtered point cloud
  filtered_pub = nh.advertise<sensor_msgs::PointCloud2>(_output_cloud_topic, 1);

  // Initialize TF buffer
  tf2_ros::TransformListener tf_listener(tf_buffer);

  tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>();

  // Subscribe to the input point cloud topic
  ros::Subscriber sub = nh.subscribe<sensor_msgs::PointCloud2>(_input_cloud_topic, 1, filterPointCloud);

  ros::spin();

  return 0;
}
