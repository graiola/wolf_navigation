// gridmap_to_costmap_converter_fixed.cpp
//
// Robust conversion from grid_map_msgs/GridMap layer (e.g. traversability) to nav_msgs/OccupancyGrid
// for use with costmap_2d::StaticLayer (move_base).
//
// Key fixes vs previous version:
//  - NO raw mat.data() access, NO reverse-index trick.
//  - Deterministic mapping by iterating OccupancyGrid cells (x,y) and querying GridMap by world position.
//  - Supports inversion safely (invert_traversability OR in_max < in_min).
//  - Optional latching, and debug stats computed without allocating full vectors.
//
// Build deps (ROS1):
//   grid_map_ros, grid_map_core
//
// Params (~ private):
//   in_topic (string)                  default: "/grid_map"
//   layer (string)                     default: "traversability"
//   out_topic (string)                 default: "/traversability_costmap"
//   out_frame (string)                 default: "" (use msg frame)
//   latch (bool)                       default: false
//   unknown_value (int)                default: -1
//
//   // Input normalization
//   in_min (double)                    default: 0.0
//   in_max (double)                    default: 1.0
//   clamp_input (bool)                 default: true
//   invert_traversability (bool)       default: false   // if traversability is "goodness" (1=good), set true
//
//   // Mapping mode (applied after normalize/invert): produces "badness" in [0..1]
//   cost_mapping_mode (string)         "linear" | "power" | "sigmoid"   default: "linear"
//   power_exponent (double)            default: 4.0
//   sigmoid_alpha (double)             default: 8.0
//   sigmoid_mid (double)               default: 0.5
//
//   // Threshold-based occupancy costs (recommended for StaticLayer)
//   use_threshold_costs (bool)         default: true
//   free_value (int)                   default: 0
//   lethal_value (int)                 default: 100
//   soft_threshold (double)            default: 0.30   // badness <= soft -> free
//   lethal_threshold (double)          default: 0.70   // badness >= lethal -> lethal
//
//   // Optional: treat NaN/Inf as unknown (recommended)
//   nan_is_unknown (bool)              default: true
//
//   // Debug
//   debug (bool)                       default: true
//   debug_throttle_sec (double)        default: 1.0
//
// Notes for costmap_2d::StaticLayer consumers:
//  - To preserve graded costs 1..99, set:  trinary_costmap: false
//  - Ensure frames match: out.header.frame_id must equal the costmap global_frame.
//
// Author: (you)
//

#include <ros/ros.h>

#include <grid_map_msgs/GridMap.h>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>

#include <nav_msgs/OccupancyGrid.h>

#include <cmath>
#include <limits>
#include <string>
#include <algorithm>

static inline bool isFinite(double v) { return std::isfinite(v); }
static inline double clamp01(double v) { return std::max(0.0, std::min(1.0, v)); }

struct RunningStats01
{
  int total = 0;
  int finite = 0;
  double mn = std::numeric_limits<double>::max();
  double mx = std::numeric_limits<double>::lowest();
  double sum = 0.0;
  int bins[5] = {0,0,0,0,0};

  void add(double v)
  {
    total++;
    if (!isFinite(v)) return;
    finite++;
    mn = std::min(mn, v);
    mx = std::max(mx, v);
    sum += v;

    const double x = clamp01(v);
    int b = static_cast<int>(std::floor(x * 5.0));
    b = std::min(4, std::max(0, b));
    bins[b]++;
  }
};

class GridMapToCostmapConverter
{
public:
  GridMapToCostmapConverter(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : nh_(nh), pnh_(pnh)
  {
    pnh_.param<std::string>("in_topic",  in_topic_,  std::string("/grid_map"));
    pnh_.param<std::string>("layer",     layer_,     std::string("traversability"));
    pnh_.param<std::string>("out_topic", out_topic_, std::string("/traversability_costmap"));
    pnh_.param<std::string>("out_frame", out_frame_, std::string(""));

    pnh_.param<bool>("latch", latch_, false);
    pnh_.param<int>("unknown_value", unknown_value_, -1);

    // Input normalization
    pnh_.param<double>("in_min", in_min_, 0.0);
    pnh_.param<double>("in_max", in_max_, 1.0);
    pnh_.param<bool>("clamp_input", clamp_input_, true);
    pnh_.param<bool>("invert_traversability", invert_traversability_, false);

    // Mapping mode
    pnh_.param<std::string>("cost_mapping_mode", cost_mapping_mode_, std::string("linear")); // linear/power/sigmoid
    pnh_.param<double>("power_exponent", power_exponent_, 4.0);
    pnh_.param<double>("sigmoid_alpha",  sigmoid_alpha_,  8.0);
    pnh_.param<double>("sigmoid_mid",    sigmoid_mid_,    0.5);

    // Threshold-based costs
    pnh_.param<bool>("use_threshold_costs", use_threshold_costs_, true);
    pnh_.param<int>("free_value",   free_value_,   0);
    pnh_.param<int>("lethal_value", lethal_value_, 100);
    pnh_.param<double>("soft_threshold",   soft_threshold_,   0.30);
    pnh_.param<double>("lethal_threshold", lethal_threshold_, 0.70);

    pnh_.param<bool>("nan_is_unknown", nan_is_unknown_, true);

    // Debug
    pnh_.param<bool>("debug", debug_, true);
    pnh_.param<double>("debug_throttle_sec", debug_throttle_sec_, 1.0);

    // Sanity
    if (debug_throttle_sec_ < 0.05) debug_throttle_sec_ = 0.05;

    soft_threshold_   = clamp01(soft_threshold_);
    lethal_threshold_ = clamp01(lethal_threshold_);
    if (lethal_threshold_ < soft_threshold_) std::swap(lethal_threshold_, soft_threshold_);

    free_value_   = std::max(0, std::min(100, free_value_));
    lethal_value_ = std::max(0, std::min(100, lethal_value_));
    if (lethal_value_ < free_value_) std::swap(lethal_value_, free_value_);

    pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(out_topic_, 1, latch_);
    sub_ = nh_.subscribe(in_topic_, 1, &GridMapToCostmapConverter::callback, this);

    ROS_INFO_STREAM("[gridmap_to_costmap_converter] Listening:  " << in_topic_);
    ROS_INFO_STREAM("[gridmap_to_costmap_converter] Publishing: " << out_topic_ << " (latch=" << (latch_?"true":"false") << ")");
    ROS_INFO_STREAM("[gridmap_to_costmap_converter] Layer:      " << layer_);
    ROS_INFO_STREAM("[gridmap_to_costmap_converter] out_frame:  " << (out_frame_.empty() ? "<msg_frame>" : out_frame_));
    ROS_INFO_STREAM("[gridmap_to_costmap_converter] normalize:  in_min=" << in_min_ << " in_max=" << in_max_
                    << " clamp=" << (clamp_input_?"true":"false")
                    << " invert_traversability=" << (invert_traversability_?"true":"false")
                    << " (note: in_max<in_min also implies inversion)");
    ROS_INFO_STREAM("[gridmap_to_costmap_converter] mode:       " << cost_mapping_mode_
                    << " (power_exponent=" << power_exponent_
                    << " sigmoid_alpha=" << sigmoid_alpha_
                    << " sigmoid_mid=" << sigmoid_mid_ << ")");
    ROS_INFO_STREAM("[gridmap_to_costmap_converter] thresholdCosts: " << (use_threshold_costs_ ? "true" : "false")
                    << " soft=" << soft_threshold_ << " lethal=" << lethal_threshold_
                    << " free_value=" << free_value_ << " lethal_value=" << lethal_value_);
  }

private:
  // Normalize to 0..1 using in_min/in_max. Supports inversion if (in_max < in_min) OR invert_traversability=true.
  // Output is "goodness" in [0..1] unless invert_traversability flips it; after inversion we treat it as "badness".
  double normalize01(double v) const
  {
    if (!isFinite(v)) return std::numeric_limits<double>::quiet_NaN();

    const double denom = (in_max_ - in_min_);
    if (std::abs(denom) < 1e-12) {
      return std::numeric_limits<double>::quiet_NaN();
    }

    // This works even if denom is negative (i.e., in_max < in_min) -> automatically inverted.
    double x = (v - in_min_) / denom;

    if (clamp_input_) x = clamp01(x);
    return x;
  }

  // Mapping mode applied to "badness" in [0..1]
  double applyMapping(double bad01) const
  {
    if (!isFinite(bad01)) return bad01;
    const double t = clamp01(bad01);

    if (cost_mapping_mode_ == "power") {
      return clamp01(std::pow(t, std::max(0.0, power_exponent_)));
    }
    if (cost_mapping_mode_ == "sigmoid") {
      const double a = sigmoid_alpha_;
      const double m = sigmoid_mid_;
      const double s = 1.0 / (1.0 + std::exp(-a * (t - m)));
      return clamp01(s);
    }
    // linear default
    return t;
  }

  // Map badness [0..1] to occupancy [free_value..lethal_value] with thresholds
  int toThresholdCost(double bad01_mapped) const
  {
    if (!isFinite(bad01_mapped)) return unknown_value_;

    if (bad01_mapped <= soft_threshold_) return free_value_;
    if (bad01_mapped >= lethal_threshold_) return lethal_value_;

    const double span = std::max(lethal_threshold_ - soft_threshold_, 1e-9);
    const double a = (bad01_mapped - soft_threshold_) / span; // 0..1
    const double c = static_cast<double>(free_value_) + a * static_cast<double>(lethal_value_ - free_value_);
    int cost = static_cast<int>(std::llround(c));
    cost = std::max(free_value_, std::min(lethal_value_, cost));
    return cost;
  }

  bool shouldDebugPrint(const ros::Time& stamp)
  {
    if (!debug_) return false;
    if (last_debug_time_.isZero()) { last_debug_time_ = stamp; return true; }
    if ((stamp - last_debug_time_).toSec() >= debug_throttle_sec_) { last_debug_time_ = stamp; return true; }
    return false;
  }

  void printStats(const std::string& tag, const RunningStats01& s) const
  {
    if (!debug_) return;

    if (s.finite == 0) {
      ROS_WARN("[gridmap_to_costmap_converter] %s stats: finite=0/%d", tag.c_str(), s.total);
      return;
    }
    const double avg = s.sum / static_cast<double>(s.finite);
    ROS_INFO("[gridmap_to_costmap_converter] %s stats: min=%.6f max=%.6f avg=%.6f finite=%d/%d hist=[%d,%d,%d,%d,%d]",
             tag.c_str(), s.mn, s.mx, avg, s.finite, s.total,
             s.bins[0], s.bins[1], s.bins[2], s.bins[3], s.bins[4]);
  }

  void callback(const grid_map_msgs::GridMap::ConstPtr& msg)
  {
    grid_map::GridMap gridMap;
    try {
      grid_map::GridMapRosConverter::fromMessage(*msg, gridMap);
    } catch (const std::exception& e) {
      ROS_WARN("[gridmap_to_costmap_converter] fromMessage exception: %s", e.what());
      return;
    } catch (...) {
      ROS_WARN("[gridmap_to_costmap_converter] Failed to convert GridMap message.");
      return;
    }

    if (!gridMap.exists(layer_)) {
      ROS_WARN_THROTTLE(2.0, "[gridmap_to_costmap_converter] Layer '%s' not found.", layer_.c_str());
      return;
    }

    // --- OccupancyGrid geometry from GridMap (axis-aligned, origin at lower-left corner) ---
    // GridMap represents a rectangular map centered at gridMap.getPosition() with size gridMap.getLength().
    const double res = gridMap.getResolution();
    const auto size = gridMap.getSize();      // (size_x, size_y)
    const auto length = gridMap.getLength();  // (len_x, len_y) in meters
    const auto center = gridMap.getPosition();// (x,y) center in world frame

    const unsigned int width  = static_cast<unsigned int>(size.x());
    const unsigned int height = static_cast<unsigned int>(size.y());
    const size_t nCells = static_cast<size_t>(width) * static_cast<size_t>(height);

    if (width == 0 || height == 0) {
      ROS_WARN_THROTTLE(1.0, "[gridmap_to_costmap_converter] Empty grid map size.");
      return;
    }

    // lower-left corner in world coordinates
    const double origin_x = center.x() - 0.5 * length.x();
    const double origin_y = center.y() - 0.5 * length.y();

    nav_msgs::OccupancyGrid out;
    out.header.stamp = msg->info.header.stamp;
    out.header.frame_id = out_frame_.empty() ? msg->info.header.frame_id : out_frame_;

    out.info.resolution = res;
    out.info.width  = width;
    out.info.height = height;
    out.info.origin.position.x = origin_x;
    out.info.origin.position.y = origin_y;
    out.info.origin.position.z = 0.0;
    out.info.origin.orientation.w = 1.0; // axis-aligned

    out.data.assign(nCells, static_cast<int8_t>(unknown_value_));

    const bool do_debug = shouldDebugPrint(out.header.stamp);
    RunningStats01 stats_good01;
    RunningStats01 stats_bad01_mapped;

    // For each OccupancyGrid cell, sample GridMap at the cell center in world coordinates.
    // This avoids all transposes/rotations caused by raw matrix memory order.
    for (unsigned int y = 0; y < height; ++y) {
      const double wy = origin_y + (static_cast<double>(y) + 0.5) * res;
      for (unsigned int x = 0; x < width; ++x) {
        const double wx = origin_x + (static_cast<double>(x) + 0.5) * res;

        const size_t idx = static_cast<size_t>(x) + static_cast<size_t>(y) * static_cast<size_t>(width);

        grid_map::Position p(wx, wy);
        grid_map::Index index;
        if (!gridMap.getIndex(p, index)) {
          out.data[idx] = static_cast<int8_t>(unknown_value_);
          if (do_debug) { stats_good01.add(std::numeric_limits<double>::quiet_NaN()); stats_bad01_mapped.add(std::numeric_limits<double>::quiet_NaN()); }
          continue;
        }

        const float raw = gridMap.at(layer_, index);
        const double v = static_cast<double>(raw);

        // Normalize to [0..1] "goodness" (unless in_min/in_max define otherwise)
        const double good01 = normalize01(v);

        // Optionally interpret traversability as goodness (1=good) and convert to badness.
        // If in_max < in_min, normalize01 already inverts; this param is an additional explicit flip.
        double good01_adj = good01;
        if (invert_traversability_ && isFinite(good01_adj)) {
          good01_adj = 1.0 - good01_adj;
        }

        // We treat the value after optional invert as "badness" (0 good, 1 bad).
        const double bad01 = good01_adj;

        // Apply curve shaping
        const double bad01_mapped = applyMapping(bad01);

        if (do_debug) {
          stats_good01.add(good01_adj);
          stats_bad01_mapped.add(bad01_mapped);
        }

        // Convert to occupancy
        if (!isFinite(bad01_mapped)) {
          out.data[idx] = static_cast<int8_t>(unknown_value_);
          continue;
        }

        int occ;
        if (use_threshold_costs_) {
          occ = toThresholdCost(bad01_mapped); // 0..100 (or unknown)
        } else {
          // Linear map to 0..100 for OccupancyGrid
          occ = static_cast<int>(std::llround(clamp01(bad01_mapped) * 100.0));
        }

        if (occ < 0) {
          out.data[idx] = static_cast<int8_t>(unknown_value_);
        } else {
          occ = std::max(0, std::min(100, occ));
          out.data[idx] = static_cast<int8_t>(occ);
        }
      }
    }

    if (do_debug) {
      printStats(layer_ + " (normalized/adjusted in [0..1])", stats_good01);
      printStats(layer_ + " (badness mapped [0..1], mode=" + cost_mapping_mode_ + ")", stats_bad01_mapped);
    }

    pub_.publish(out);
  }

private:
  ros::NodeHandle nh_, pnh_;
  ros::Subscriber sub_;
  ros::Publisher pub_;

  std::string in_topic_;
  std::string out_topic_;
  std::string layer_;
  std::string out_frame_;

  bool latch_{false};
  int unknown_value_{-1};

  double in_min_{0.0}, in_max_{1.0};
  bool clamp_input_{true};
  bool invert_traversability_{false};

  std::string cost_mapping_mode_{"linear"};
  double power_exponent_{4.0};
  double sigmoid_alpha_{8.0};
  double sigmoid_mid_{0.5};

  bool use_threshold_costs_{true};
  int free_value_{0};
  int lethal_value_{100};
  double soft_threshold_{0.30};
  double lethal_threshold_{0.70};

  bool nan_is_unknown_{true}; // kept for future extension (currently NaN -> unknown via isFinite checks)

  bool debug_{true};
  double debug_throttle_sec_{1.0};
  ros::Time last_debug_time_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "traversability_gridmap_to_costmap_node"); // keep your node name
  ros::NodeHandle nh, pnh("~");
  GridMapToCostmapConverter node(nh, pnh);
  ros::spin();
  return 0;
}
