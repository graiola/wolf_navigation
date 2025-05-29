#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <wolf_msgs/MapAnnotations.h>
#include <geometry_msgs/Pose.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <vector>
#include <cmath>
#include <algorithm>

class ObjectHeatmap
{
public:
  ObjectHeatmap(ros::NodeHandle& nh)
    : map_ready_(false)
  {
    nh.param("map_frame", map_frame_, std::string("map"));
    nh.param("decay_rate", decay_rate_, 0.95); // 0.0–1.0
    nh.param("kernel_radius", kernel_radius_, 3); // how far to spread the likelihood
    nh.param("score_scale", score_scale_, 1.0);   // multiply detection score

    map_sub_ = nh.subscribe("/map", 1, &ObjectHeatmap::mapCallback, this);
    annotations_sub_ = nh.subscribe("/map_annotations", 1, &ObjectHeatmap::annotationCallback, this);
    heatmap_pub_ = nh.advertise<nav_msgs::OccupancyGrid>("/object_likelihood_map", 1);
  }

  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg)
  {
    static_map_ = *msg;
    size_x_ = static_map_.info.width;
    size_y_ = static_map_.info.height;
    resolution_ = static_map_.info.resolution;
    origin_x_ = static_map_.info.origin.position.x;
    origin_y_ = static_map_.info.origin.position.y;

    heatmap_.resize(size_x_ * size_y_, 0.0f);
    map_ready_ = true;

    ROS_INFO("Received static map: %u x %u @ %.2f m/cell", size_x_, size_y_, resolution_);
  }

  void annotationCallback(const wolf_msgs::MapAnnotations::ConstPtr& msg)
  {
    if (!map_ready_) return;

    // Decay existing values
    for (auto& val : heatmap_)
      val *= decay_rate_;

    for (const auto& ann : msg->annotations)
    {
      unsigned int mx, my;
      if (!worldToMap(ann.pose.position.x, ann.pose.position.y, mx, my)) continue;

      float score = static_cast<float>(ann.score * score_scale_);

      // Spread influence with Gaussian-like kernel
      for (int dx = -kernel_radius_; dx <= kernel_radius_; ++dx)
      {
        for (int dy = -kernel_radius_; dy <= kernel_radius_; ++dy)
        {
          int nx = static_cast<int>(mx) + dx;
          int ny = static_cast<int>(my) + dy;
          if (nx < 0 || ny < 0 || nx >= static_cast<int>(size_x_) || ny >= static_cast<int>(size_y_)) continue;

          unsigned int nidx = ny * size_x_ + nx;
          float distance_sq = dx * dx + dy * dy;
          float weight = std::exp(-distance_sq / 2.0f);  // Gaussian decay
          heatmap_[nidx] += score * weight;
        }
      }
    }

    publishHeatmap();
  }

  void publishHeatmap()
  {
    nav_msgs::OccupancyGrid grid;
    grid.header.stamp = ros::Time::now();
    grid.header.frame_id = map_frame_;
    grid.info.resolution = resolution_;
    grid.info.width = size_x_;
    grid.info.height = size_y_;
    grid.info.origin.position.x = origin_x_;
    grid.info.origin.position.y = origin_y_;
    grid.info.origin.orientation.w = 1.0;

    grid.data.resize(size_x_ * size_y_);
    float max_val = *std::max_element(heatmap_.begin(), heatmap_.end());
    if (max_val == 0.0f) max_val = 1.0f;

    for (size_t i = 0; i < heatmap_.size(); ++i)
    {
      float norm = heatmap_[i] / max_val;
      grid.data[i] = static_cast<int8_t>(std::min(100.0f, norm * 100.0f));
    }

    heatmap_pub_.publish(grid);
  }

  const std::vector<float>& getHeatmap() const { return heatmap_; }

private:
  ros::Subscriber map_sub_;
  ros::Subscriber annotations_sub_;
  ros::Publisher heatmap_pub_;

  bool map_ready_;
  nav_msgs::OccupancyGrid static_map_;

  unsigned int size_x_, size_y_;
  double resolution_, origin_x_, origin_y_;
  double decay_rate_;
  int kernel_radius_;
  double score_scale_;
  std::string map_frame_;

  std::vector<float> heatmap_;

  bool worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my)
  {
    if (wx < origin_x_ || wy < origin_y_)
      return false;

    mx = static_cast<unsigned int>((wx - origin_x_) / resolution_);
    my = static_cast<unsigned int>((wy - origin_y_) / resolution_);

    if (mx >= size_x_ || my >= size_y_)
      return false;

    return true;
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "object_heatmap_node");
  ros::NodeHandle nh("~");

  try
  {
    ObjectHeatmap heatmap(nh);
    ros::spin();
  }
  catch (const std::exception& e)
  {
    ROS_FATAL_STREAM("Heatmap node exception: " << e.what());
    return 1;
  }

  return 0;
}
