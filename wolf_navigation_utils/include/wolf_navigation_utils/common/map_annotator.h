#ifndef WOLF_NAVIGATION_MAP_ANNOTATOR_H
#define WOLF_NAVIGATION_MAP_ANNOTATOR_H

#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>
#include <sensor_msgs/PointCloud2.h>
#include <wolf_msgs/Object.h>
#include <pcl/common/centroid.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <unordered_map>
#include <vector>
#include <set>
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

#include <ros/time.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Point.h>
#include <unordered_map>
#include <deque>
#include <vector>
#include <tuple>
#include <string>
#include <set>
#include <cmath>
#include <limits>

class ObjectTracker {
public:
  ObjectTracker(double timeout = -1.0,
                double radius = 0.5,
                int min_observations = 10,
                double max_update_jump = 2.0,
                double smoothing_alpha = 0.35,
                bool prefer_label_association = true)
    : timeout_(timeout),
      radius_(radius),
      min_observations_(std::max(1, min_observations)),
      max_update_jump_(max_update_jump),
      smoothing_alpha_(std::max(0.0, std::min(1.0, smoothing_alpha))),
      prefer_label_association_(prefer_label_association),
      history_size_(std::max(5, std::max(1, min_observations))) {}

  int update(int id, const geometry_msgs::Pose& new_pose, const ros::Time& stamp, const std::string& label) {
    if (!std::isfinite(new_pose.position.x) ||
        !std::isfinite(new_pose.position.y) ||
        !std::isfinite(new_pose.position.z)) {
      return -1;
    }

    int resolved_id = -1;
    const bool has_valid_detector_id = id >= 0;

    if (has_valid_detector_id) {
      auto existing_it = objects_.find(id);
      if (existing_it != objects_.end()) {
        resolved_id = id;

        const bool label_mismatch =
          prefer_label_association_ &&
          !existing_it->second.label.empty() &&
          !label.empty() &&
          existing_it->second.label != label;
        const bool jump_too_large =
          max_update_jump_ > 0.0 &&
          euclideanDistance(new_pose.position, existing_it->second.pose.position) > max_update_jump_;

        if (label_mismatch || jump_too_large) {
          int nearby = findNearbyTrackedId(
            new_pose,
            prefer_label_association_ ? &label : nullptr,
            id);
          if (nearby != -1) {
            resolved_id = nearby;
          } else if (jump_too_large) {
            return -1;
          }
        }
      }
    }

    if (resolved_id == -1) {
      if (prefer_label_association_ && !label.empty()) {
        resolved_id = findNearbyTrackedId(new_pose, &label);
      }
      if (resolved_id == -1) {
        resolved_id = findNearbyTrackedId(new_pose);
      }
      if (resolved_id == -1) {
        if (has_valid_detector_id && id < 10000) {
          // Keep low detector IDs stable when available.
          resolved_id = id;
        } else {
          resolved_id = next_internal_id_++;
        }
      }
    }

    auto it = objects_.find(resolved_id);
    if (it != objects_.end() && max_update_jump_ > 0.0) {
      const double jump = euclideanDistance(new_pose.position, it->second.pose.position);
      if (jump > max_update_jump_) {
        int nearby = findNearbyTrackedId(
          new_pose,
          prefer_label_association_ ? &label : nullptr,
          resolved_id);
        if (nearby != -1) {
          resolved_id = nearby;
          it = objects_.find(resolved_id);
        } else {
          return -1;
        }
      }
    }

    auto& tracked = objects_[resolved_id];
    const bool is_new_track = (tracked.observation_count == 0);
    tracked.label = label;
    tracked.last_seen = stamp;
    tracked.observation_count++;

    tracked.positions.push_back(new_pose.position);
    if (tracked.positions.size() > history_size_) {
      tracked.positions.pop_front();
    }

    const geometry_msgs::Point median = medianPoint(tracked.positions);
    if (is_new_track) {
      tracked.pose.position = median;
    } else {
      tracked.pose.position.x =
        tracked.pose.position.x + smoothing_alpha_ * (median.x - tracked.pose.position.x);
      tracked.pose.position.y =
        tracked.pose.position.y + smoothing_alpha_ * (median.y - tracked.pose.position.y);
      tracked.pose.position.z =
        tracked.pose.position.z + smoothing_alpha_ * (median.z - tracked.pose.position.z);
    }
    tracked.pose.orientation = new_pose.orientation;
    lost_ids_.erase(resolved_id);

    // Suppress object until it has enough observations.
    if (tracked.observation_count < min_observations_) {
      return -1;
    }

    return resolved_id;
  }

  std::vector<std::tuple<int, geometry_msgs::Pose, std::string>> getLostObjects(
    const ros::Time& now,
    const std::set<int>& active_ids) {
    std::vector<std::tuple<int, geometry_msgs::Pose, std::string>> lost;

    for (auto it = objects_.begin(); it != objects_.end(); ) {
      int id = it->first;
      const auto& tracked = it->second;

      if (active_ids.find(id) != active_ids.end()) {
        ++it;
        continue;
      }

      if (timeout_ >= 0.0 && (now - tracked.last_seen).toSec() > timeout_) {
        lost_ids_.erase(id);
        it = objects_.erase(it);
        continue;
      }

      if (lost_ids_.count(id) == 0) {
        lost.emplace_back(id, tracked.pose, tracked.label);
        lost_ids_.insert(id);
      }

      ++it;
    }

    return lost;
  }

  const geometry_msgs::Pose& getPose(int id) const {
    auto it = objects_.find(id);
    if (it != objects_.end()) return it->second.pose;
    static const geometry_msgs::Pose empty;
    return empty;
  }

  int getObservationCount(int id) const {
    auto it = objects_.find(id);
    return it != objects_.end() ? it->second.observation_count : 0;
  }

private:
  struct Tracked {
    std::deque<geometry_msgs::Point> positions;
    geometry_msgs::Pose pose;
    ros::Time last_seen;
    std::string label;
    int observation_count = 0;
  };

  static double medianFromVector(std::vector<double> values) {
    if (values.empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const size_t mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + mid, values.end());
    double median = values[mid];
    if (values.size() % 2 == 0) {
      const auto max_it = std::max_element(values.begin(), values.begin() + mid);
      median = 0.5 * (median + *max_it);
    }
    return median;
  }

  static geometry_msgs::Point medianPoint(const std::deque<geometry_msgs::Point>& points) {
    geometry_msgs::Point out;
    std::vector<double> xs;
    std::vector<double> ys;
    std::vector<double> zs;
    xs.reserve(points.size());
    ys.reserve(points.size());
    zs.reserve(points.size());

    for (const auto& p : points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      xs.push_back(p.x);
      ys.push_back(p.y);
      zs.push_back(p.z);
    }

    if (xs.empty()) {
      out.x = out.y = out.z = 0.0;
      return out;
    }

    out.x = medianFromVector(xs);
    out.y = medianFromVector(ys);
    out.z = medianFromVector(zs);
    return out;
  }

  double euclideanDistance(const geometry_msgs::Point& a, const geometry_msgs::Point& b) const {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  int findNearbyTrackedId(const geometry_msgs::Pose& pose,
                          const std::string* label_filter = nullptr,
                          int exclude_id = -1) const {
    int best_id = -1;
    double best_dist = std::numeric_limits<double>::max();

    for (const auto& entry : objects_) {
      const int existing_id = entry.first;
      const Tracked& tracked = entry.second;

      if (existing_id == exclude_id) {
        continue;
      }
      if (label_filter != nullptr && !label_filter->empty() && tracked.label != *label_filter) {
        continue;
      }

      const double dist = euclideanDistance(pose.position, tracked.pose.position);
      if (dist < radius_ && dist < best_dist) {
        best_dist = dist;
        best_id = existing_id;
      }
    }

    return best_id;
  }

  std::unordered_map<int, Tracked> objects_;
  std::set<int> lost_ids_;
  int next_internal_id_ = 10000;
  double timeout_;
  double radius_;
  int min_observations_;
  double max_update_jump_;
  double smoothing_alpha_;
  bool prefer_label_association_;
  size_t history_size_;
};


inline sensor_msgs::PointCloud2 cropPointCloud(const sensor_msgs::PointCloud2::ConstPtr& original_pc, const wolf_msgs::Object& bb) {
  sensor_msgs::PointCloud2 cropped_pc = *original_pc;
  int width = original_pc->width;
  int height = original_pc->height;

  int center_x = static_cast<int>(bb.centroid[0]);
  int center_y = static_cast<int>(bb.centroid[1]);
  int box_width = static_cast<int>(bb.size[0]);
  int box_height = static_cast<int>(bb.size[1]);

  int xmin = std::max(0, center_x - box_width / 2);
  int xmax = std::min(width - 1, center_x + box_width / 2);
  int ymin = std::max(0, center_y - box_height / 2);
  int ymax = std::min(height - 1, center_y + box_height / 2);

  sensor_msgs::PointCloud2 out;
  out.header = original_pc->header;
  out.fields = original_pc->fields;
  out.point_step = original_pc->point_step;
  out.is_bigendian = original_pc->is_bigendian;
  out.is_dense = false;
  out.height = 1;
  out.width = 0;

  for (int r = ymin; r <= ymax; ++r) {
    for (int c = xmin; c <= xmax; ++c) {
      size_t index = r * original_pc->row_step + c * original_pc->point_step;
      if (index + original_pc->point_step > original_pc->data.size()) continue;

      out.data.insert(out.data.end(),
                      original_pc->data.begin() + index,
                      original_pc->data.begin() + index + original_pc->point_step);
      out.width++;
    }
  }

  out.row_step = out.width * out.point_step;
  return out;
}

inline geometry_msgs::PoseStamped getCentroid(sensor_msgs::PointCloud2& pc) {
  pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2());
  pcl_conversions::toPCL(pc, *cloud);
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromPCLPointCloud2(*cloud, *pcl_cloud);

  pcl::CentroidPoint<pcl::PointXYZ> centroid;
  int valid_points = 0;
  for (const auto& pt : pcl_cloud->points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
    if (pt.z < 0.1 || pt.z > 10.0) continue;
    centroid.add(pt);
    valid_points++;
  }

  geometry_msgs::PoseStamped p;
  p.header = pc.header;
  p.pose.orientation.w = 1.0;

  if (valid_points >= 3) {
    pcl::PointXYZ result;
    centroid.get(result);
    p.pose.position.x = result.x;
    p.pose.position.y = result.y;
    p.pose.position.z = result.z;
  } else {
    p.pose.position.x = p.pose.position.y = p.pose.position.z = std::numeric_limits<double>::quiet_NaN();
    ROS_WARN_THROTTLE(1.0, "Not enough valid points to compute a stable centroid");
  }

  return p;
}

#endif // WOLF_NAVIGATION_MAP_ANNOTATOR_H
