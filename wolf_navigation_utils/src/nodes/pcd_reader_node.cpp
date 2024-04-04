#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>

class PcdReaderNode {
public:
    PcdReaderNode() : priv_nh_("~") {
        // Parameters
        priv_nh_.param<std::string>("pcd_file_path", pcd_file_path_, "");
        priv_nh_.param<bool>("apply_filters", apply_filters_, false); // Default: false
        priv_nh_.param<double>("leaf_size", leaf_size_, 0.1); // Default: 0.1
        priv_nh_.param<double>("z_min", z_min_, 0.0); // Default: 0.0
        priv_nh_.param<double>("z_max", z_max_, 2.0); // Default: 2.0
        priv_nh_.param<std::string>("pointcloud_frame", pointcloud_frame_, "map"); // Default: "map"
        priv_nh_.param<std::string>("pointcloud_topic", pointcloud_topic_, "map_3d"); // Default: "map_3d"

        // Publishers
        pub_cloud_ = nh_.advertise<sensor_msgs::PointCloud2>(pointcloud_topic_, 1);

        // Read PCD file and publish point cloud
        publishPointCloud();
    }

    void publishPointCloud() {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

        if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_file_path_, *cloud) == -1) {
            ROS_ERROR("Couldn't read PCD file");
            return;
        }

        // Optionally apply filters
        if (apply_filters_) {
            applyFilters(cloud);
        }

        // Convert to ROS data type
        sensor_msgs::PointCloud2 output_msg;
        pcl::toROSMsg(*cloud, output_msg);
        output_msg.header.frame_id = pointcloud_frame_;

        // Publish the data
        pub_cloud_.publish(output_msg);
        ROS_INFO("Published point cloud from PCD file");
    }

    void applyFilters(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
        // Optionally apply filters
        // Example: VoxelGrid Downsampling
        pcl::VoxelGrid<pcl::PointXYZ> voxel_grid_filter;
        voxel_grid_filter.setInputCloud(cloud);
        voxel_grid_filter.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
        voxel_grid_filter.filter(*cloud);

        // Example: PassThrough Filter (Z axis)
        pcl::PassThrough<pcl::PointXYZ> pass_filter;
        pass_filter.setInputCloud(cloud);
        pass_filter.setFilterFieldName("z");
        pass_filter.setFilterLimits(z_min_, z_max_);
        pass_filter.filter(*cloud);
    }

private:
    ros::NodeHandle priv_nh_;
    ros::NodeHandle nh_;
    ros::Publisher pub_cloud_;
    std::string pcd_file_path_;
    bool apply_filters_;
    double leaf_size_;
    double z_min_;
    double z_max_;
    std::string pointcloud_frame_;
    std::string pointcloud_topic_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pcd_reader_node");
    PcdReaderNode node;
    ros::spin();
    return 0;
}
