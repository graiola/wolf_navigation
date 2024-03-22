#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_srvs/Empty.h>

#include <tf/transform_listener.h>

#include <pcl/filters/passthrough.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>

#include <pcl_ros/point_cloud.h>
#include <pcl_ros/transforms.h>

#include <cmath>
#include <wolf_controller_utils/tools.h>

static std::string _tf_prefix     = "";
static std::string _fixed_frame   = "world";
static std::string _pc_topic_in   = "lidar_points";
static std::string _pc_topic_out  = "lidar_points_merged";
static std::string _output_file   = "/tmp/pointcloud_merged.pcd";
static double _leaf_size          = 0.1; // 10cm
static int _decimate              = 10;
static long long _cnt             = 0;

static ros::Publisher _pc_pub;
static std::shared_ptr<tf::TransformListener> _tf_listener;

static geometry_msgs::TransformStamped _fixed_T_pc;
static sensor_msgs::PointCloud2 _output_cloud_msg;

static pcl::PointCloud<pcl::PointXYZ> _merged_cloud;
static std::mutex _mtx;

void pointcloudCallback(const sensor_msgs::PointCloud2::ConstPtr& input_cloud_msg);
bool savePCDCallback(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);

int main(int argc, char *argv[])
{
  // Start node
  ros::init(argc, argv, "pointcloud_merger");
  ros::NodeHandle nh;

  _tf_listener.reset(new tf::TransformListener());

  // Set up parameters.
  ros::NodeHandle private_nh("~");
  private_nh.getParam("tf_prefix",    _tf_prefix);
  private_nh.getParam("fixed_frame",  _fixed_frame);
  private_nh.getParam("pc_topic_in",  _pc_topic_in);
  private_nh.getParam("pc_topic_out", _pc_topic_out);
  private_nh.getParam("leaf_size",    _leaf_size);
  private_nh.getParam("decimate",     _decimate);
  private_nh.getParam("output_file",  _output_file);


  wolf_controller_utils::fixTFprefix(_tf_prefix);

  _fixed_frame = _tf_prefix + _fixed_frame;

  // Set up a publisher for the filtered point cloud
  // and initialize the buffer so we can lookup transforms
  _pc_pub = nh.advertise<sensor_msgs::PointCloud2>(_pc_topic_out, 1);

  // Advertise the service
  ros::ServiceServer pc_srv = nh.advertiseService("save_point_cloud", &savePCDCallback);

  // Subscribe to the original point cloud topic
  ros::Subscriber pc_sub = nh.subscribe(_pc_topic_in, 1, &pointcloudCallback);

  ros::spin();
}

void pointcloudCallback(const sensor_msgs::PointCloud2ConstPtr& input_cloud_msg)
{
  if(_cnt++%_decimate==0)
  {
    _mtx.lock();

    pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*input_cloud_msg, *input_cloud);

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
    voxel_filter.setInputCloud(input_cloud);
    voxel_filter.setLeafSize(_leaf_size, _leaf_size, _leaf_size);
    voxel_filter.filter(*filtered_cloud);

    pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl_ros::transformPointCloud(_fixed_frame, *filtered_cloud, *transformed_cloud, *_tf_listener);

    _merged_cloud += *transformed_cloud;

    pcl::toROSMsg(*_merged_cloud.makeShared(), _output_cloud_msg);
    _output_cloud_msg.header.seq++;
    _output_cloud_msg.header.stamp = ros::Time::now();
    _output_cloud_msg.header.frame_id = _fixed_frame;
    _pc_pub.publish(_output_cloud_msg);

    _mtx.unlock();
  }
}

bool savePCDCallback(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res)
{
  _mtx.lock();

  if (_merged_cloud.empty())
  {
    ROS_WARN("No point cloud to save.");
    return true;
  }

  if (pcl::io::savePCDFileASCII(_output_file, _merged_cloud) == 0)
    ROS_INFO("Point cloud saved to: %s", _output_file.c_str());
  else
    ROS_ERROR("Failed to save point cloud to: %s", _output_file.c_str());

  _mtx.unlock();

  return true;
}

