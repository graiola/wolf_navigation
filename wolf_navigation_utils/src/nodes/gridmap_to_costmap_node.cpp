#include <ros/ros.h>

#include <grid_map_msgs/GridMap.h>
#include <nav_msgs/OccupancyGrid.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cmath>
#include <string>
#include <vector>
#include <algorithm>

static inline bool isFinite(float v) {
  return std::isfinite(v);
}

class GridMapToCostmap2D {
public:
  GridMapToCostmap2D(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : nh_(nh)
  , pnh_(pnh)
  , tf_buffer_()
  , tf_listener_(tf_buffer_)
  {
    pnh_.param<std::string>("in_topic", in_topic_,
      "/ras_1/traversability_estimation_node/traversability_map");
    pnh_.param<std::string>("out_topic", out_topic_,
      "/ras_1/traversability_costmap");

    pnh_.param<std::string>("layer", layer_, "traversability_footprint");

    pnh_.param<double>("in_min", in_min_, 0.0);
    pnh_.param<double>("in_max", in_max_, 1.0);

    pnh_.param<int>("unknown_value", unknown_value_, -1);
    pnh_.param<int>("lethal_value",  lethal_value_, 100);
    pnh_.param<int>("free_value",    free_value_, 0);

    pnh_.param<double>("lethal_thresh", lethal_thresh_, 0.85);
    pnh_.param<double>("free_thresh",   free_thresh_, 0.10);

    // vecchio comportamento: NaN -> lethal o unknown
    pnh_.param<bool>("unknown_is_lethal", unknown_is_lethal_, false);

    pnh_.param<std::string>("out_frame", out_frame_, std::string(""));

    // NEW: gestione unknown vicino al robot
    pnh_.param<double>("free_unknown_radius", free_unknown_radius_, 0.0); // 0 = disabilitato
    pnh_.param<bool>("unknown_outside_is_lethal", unknown_outside_is_lethal_, false);
    pnh_.param<std::string>("robot_frame", robot_frame_, std::string("base_footprint"));
    pnh_.param<double>("tf_timeout", tf_timeout_, 0.03); // sec

    pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(out_topic_, 1, true);
    sub_ = nh_.subscribe(in_topic_, 1, &GridMapToCostmap2D::cb, this);

    ROS_INFO_STREAM("[gridmap_to_costmap] Subscribing: " << in_topic_);
    ROS_INFO_STREAM("[gridmap_to_costmap] Publishing:  " << out_topic_);
    ROS_INFO_STREAM("[gridmap_to_costmap] Layer:       " << layer_);
    ROS_INFO_STREAM("[gridmap_to_costmap] out_frame:    " << (out_frame_.empty() ? "<gridmap_frame>" : out_frame_));
    ROS_INFO_STREAM("[gridmap_to_costmap] robot_frame:  " << robot_frame_);
    ROS_INFO_STREAM("[gridmap_to_costmap] free_unknown_radius: " << free_unknown_radius_
                    << " unknown_outside_is_lethal=" << (unknown_outside_is_lethal_ ? "true" : "false"));
  }

private:
  double normalize(double v) const {
    if (in_max_ <= in_min_) return 0.0;
    double x = (v - in_min_) / (in_max_ - in_min_);
    if (x < 0.0) x = 0.0;
    if (x > 1.0) x = 1.0;
    return x;
  }

  int toOcc(double norm01) const {
    if (norm01 >= lethal_thresh_) return lethal_value_;
    if (norm01 <= free_thresh_)   return free_value_;

    double span = std::max(lethal_thresh_ - free_thresh_, 1e-9);
    double a = (norm01 - free_thresh_) / span; // 0..1
    int occ = static_cast<int>(std::llround(free_value_ + a * (lethal_value_ - free_value_)));
    occ = std::max(free_value_, std::min(lethal_value_, occ));
    return occ;
  }

  static bool findLayerIndex(const grid_map_msgs::GridMap& msg,
                             const std::string& layer, size_t& idx_out)
  {
    for (size_t i = 0; i < msg.layers.size(); ++i) {
      if (msg.layers[i] == layer) {
        idx_out = i;
        return true;
      }
    }
    return false;
  }

  bool extractDims(const std_msgs::MultiArrayLayout& layout,
                   int& cols, int& rows) const
  {
    if (layout.dim.size() >= 2) {
      cols = static_cast<int>(layout.dim[0].size);
      rows = static_cast<int>(layout.dim[1].size);
      return (cols > 0 && rows > 0);
    }
    return false;
  }

  bool lookupRobotXY(const std::string& map_frame,
                     const ros::Time& stamp,
                     double& rx, double& ry)
  {
    // Se disabilitato, non serve TF
    if (free_unknown_radius_ <= 0.0) return false;

    try {
      geometry_msgs::TransformStamped tf =
        tf_buffer_.lookupTransform(map_frame, robot_frame_, stamp, ros::Duration(tf_timeout_));
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
      return std::isfinite(rx) && std::isfinite(ry);
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(2.0, "[gridmap_to_costmap] TF lookup failed (%s -> %s): %s",
                        map_frame.c_str(), robot_frame_.c_str(), ex.what());
      return false;
    }
  }

  void cb(const grid_map_msgs::GridMap::ConstPtr& msg) {
    size_t li = 0;
    if (!findLayerIndex(*msg, layer_, li)) {
      ROS_WARN_THROTTLE(2.0, "[gridmap_to_costmap] Layer '%s' not found.", layer_.c_str());
      return;
    }
    if (li >= msg->data.size()) {
      ROS_WARN_THROTTLE(2.0, "[gridmap_to_costmap] Layer index out of range in msg->data.");
      return;
    }

    const auto& layerData = msg->data[li].data; // float32[]
    const auto& layout = msg->data[li].layout;
    const double res = msg->info.resolution;

    int cols = 0, rows = 0;
    if (!extractDims(layout, cols, rows)) {
      cols = static_cast<int>(std::floor(msg->info.length_x / res + 1e-6));
      rows = static_cast<int>(std::floor(msg->info.length_y / res + 1e-6));
      if (cols <= 0 || rows <= 0) {
        ROS_WARN_THROTTLE(2.0, "[gridmap_to_costmap] Invalid computed dims.");
        return;
      }
    }

    const int expected = cols * rows;
    if (static_cast<int>(layerData.size()) < expected) {
      ROS_WARN_THROTTLE(2.0,
        "[gridmap_to_costmap] layerData size=%zu < expected=%d (cols=%d rows=%d). Skipping.",
        layerData.size(), expected, cols, rows);
      return;
    }

    // DEBUG layer stats
    int finite_cnt = 0;
    double vmin = 1e9, vmax = -1e9;
    for (int i = 0; i < expected; ++i) {
      float v = layerData[i];
      if (!std::isfinite(v)) continue;
      finite_cnt++;
      vmin = std::min(vmin, (double)v);
      vmax = std::max(vmax, (double)v);
    }
    ROS_WARN_THROTTLE(1.0, "[gridmap_to_costmap] layer=%s finite=%d/%d (%.1f%%) min=%.3f max=%.3f",
      layer_.c_str(), finite_cnt, expected, 100.0*finite_cnt/expected,
      (finite_cnt>0? vmin: NAN), (finite_cnt>0? vmax: NAN));

    // Origin bottom-left
    const double cx = msg->info.pose.position.x;
    const double cy = msg->info.pose.position.y;
    const double origin_x = cx - 0.5 * msg->info.length_x;
    const double origin_y = cy - 0.5 * msg->info.length_y;

    nav_msgs::OccupancyGrid out;
    out.header.stamp = msg->info.header.stamp;
    out.header.frame_id = out_frame_.empty() ? msg->info.header.frame_id : out_frame_;

    out.info.resolution = res;
    out.info.width  = static_cast<uint32_t>(cols);
    out.info.height = static_cast<uint32_t>(rows);
    out.info.origin.position.x = origin_x;
    out.info.origin.position.y = origin_y;
    out.info.origin.position.z = 0.0;
    out.info.origin.orientation.w = 1.0;

    out.data.assign(expected, static_cast<int8_t>(unknown_value_));

    // Robot pose XY in out.header.frame_id (se disponibile)
    double rx = 0.0, ry = 0.0;
    const bool has_robot = lookupRobotXY(out.header.frame_id, out.header.stamp, rx, ry);

    // idx = col*rows + row ; flip row
    for (int col = 0; col < cols; ++col) {
      const int base = col * rows;
      for (int row = 0; row < rows; ++row) {
        const float v = layerData[base + row];

        //const int x = col;
        //const int y = (rows - 1 - row);
        //const int outIdx = x + y * cols;

        const int x = row;                 
        const int y = (cols - 1 - col);    
        const int outIdx = x + y * rows;  


        if (!isFinite(v)) {
          // NEW: NaN handling
          if (has_robot && free_unknown_radius_ > 0.0) {
            // cell center in world
            const double wx = origin_x + (static_cast<double>(x) + 0.5) * res;
            const double wy = origin_y + (static_cast<double>(y) + 0.5) * res;
            const double d = std::hypot(wx - rx, wy - ry);

            if (d <= free_unknown_radius_) {
              out.data[outIdx] = static_cast<int8_t>(free_value_);
            } else {
              const int val = (unknown_outside_is_lethal_ ? lethal_value_
                                                        : (unknown_is_lethal_ ? lethal_value_ : unknown_value_));
              out.data[outIdx] = static_cast<int8_t>(val);
            }
          } else {
            const int val = (unknown_is_lethal_ ? lethal_value_ : unknown_value_);
            out.data[outIdx] = static_cast<int8_t>(val);
          }
          continue;
        }

        const double norm = normalize(static_cast<double>(v));
        out.data[outIdx] = static_cast<int8_t>(toOcc(norm));
      }
    }

    pub_.publish(out);
  }

private:
  ros::NodeHandle nh_, pnh_;
  ros::Subscriber sub_;
  ros::Publisher pub_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string in_topic_, out_topic_;
  std::string layer_;
  std::string out_frame_;

  // NEW
  std::string robot_frame_;
  double free_unknown_radius_{0.0};
  bool unknown_outside_is_lethal_{false};
  double tf_timeout_{0.03};

  double in_min_{0.0}, in_max_{1.0};
  int unknown_value_{-1}, lethal_value_{100}, free_value_{0};
  double lethal_thresh_{0.85}, free_thresh_{0.10};
  bool unknown_is_lethal_{false};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "traversability_gridmap_to_costmap_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  GridMapToCostmap2D node(nh, pnh);
  ros::spin();
  return 0;
}
