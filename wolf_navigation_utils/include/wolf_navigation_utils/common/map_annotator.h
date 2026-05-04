#ifndef WOLF_NAVIGATION_MAP_ANNOTATOR_H
#define WOLF_NAVIGATION_MAP_ANNOTATOR_H

#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>
#include <sensor_msgs/PointCloud2.h>
#include <wolf_msgs/Object.h>
#include <pcl/common/centroid.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

class ObjectTracker {
public:
  struct Detection {
    int detector_id = -1;
    geometry_msgs::Pose pose;
    std::string label;
  };

  ObjectTracker(double timeout = -1.0,
                double radius = 0.5,
                int min_observations = 10,
                double max_update_jump = 2.0,
                double smoothing_alpha = 0.35,
                bool prefer_label_association = true,
                double kf_measurement_noise = 0.6,
                double kf_process_noise = 1.5,
                double mahalanobis_gate = 14.16,
                double track_merge_radius = 0.75)
    : timeout_(timeout),
      radius_(radius),
      min_observations_(std::max(1, min_observations)),
      max_update_jump_(max_update_jump),
      smoothing_alpha_(std::max(0.0, std::min(1.0, smoothing_alpha))),
      prefer_label_association_(prefer_label_association),
      history_size_(std::max(5, std::max(1, min_observations))),
      kf_measurement_noise_(std::max(1e-3, kf_measurement_noise)),
      kf_process_noise_(std::max(1e-3, kf_process_noise)),
      mahalanobis_gate_(std::max(1.0, mahalanobis_gate)),
      track_merge_radius_(std::max(0.0, track_merge_radius)) {}

  int update(int id, const geometry_msgs::Pose& new_pose, const ros::Time& stamp, const std::string& label) {
    Detection detection;
    detection.detector_id = id;
    detection.pose = new_pose;
    detection.label = label;
    std::vector<Detection> detections(1, detection);
    const std::vector<int> ids = updateBatch(detections, stamp);
    return ids.empty() ? -1 : ids.front();
  }

  std::vector<int> updateBatch(const std::vector<Detection>& detections, const ros::Time& stamp) {
    std::vector<int> output_ids(detections.size(), -1);
    if (detections.empty()) {
      return output_ids;
    }

    const ros::Time frame_stamp = stamp.isZero() ? ros::Time::now() : stamp;
    pruneExpired(frame_stamp);

    std::vector<size_t> valid_detection_indices;
    valid_detection_indices.reserve(detections.size());
    for (size_t i = 0; i < detections.size(); ++i) {
      if (isFinitePoint(detections[i].pose.position)) {
        valid_detection_indices.push_back(i);
      }
    }
    if (valid_detection_indices.empty()) {
      return output_ids;
    }

    for (auto& entry : objects_) {
      predict(entry.second, frame_stamp);
    }

    if (objects_.empty()) {
      for (const size_t det_idx : valid_detection_indices) {
        const int new_id = createTrack(detections[det_idx], frame_stamp);
        if (isConfirmed(new_id)) {
          output_ids[det_idx] = new_id;
        }
      }
      return output_ids;
    }

    std::vector<int> track_ids;
    track_ids.reserve(objects_.size());
    for (const auto& entry : objects_) {
      track_ids.push_back(entry.first);
    }
    std::sort(track_ids.begin(), track_ids.end());

    const size_t n_tracks = track_ids.size();
    const size_t n_detections = valid_detection_indices.size();
    const size_t n = std::max(n_tracks, n_detections);
    const double large_cost = 1e6;

    std::vector<std::vector<double>> cost_matrix(n, std::vector<double>(n, large_cost));
    for (size_t row = 0; row < n_tracks; ++row) {
      const Tracked& tracked = objects_.at(track_ids[row]);
      for (size_t col = 0; col < n_detections; ++col) {
        const size_t det_idx = valid_detection_indices[col];
        const double cost = associationCost(tracked, detections[det_idx]);
        if (std::isfinite(cost)) {
          cost_matrix[row][col] = cost;
        }
      }
    }

    const std::vector<int> assignment = hungarianSolve(cost_matrix);
    std::set<size_t> matched_detection_cols;

    for (size_t row = 0; row < n_tracks; ++row) {
      if (row >= assignment.size()) {
        continue;
      }

      const int col = assignment[row];
      if (col < 0 || static_cast<size_t>(col) >= n_detections) {
        continue;
      }

      const double pair_cost = cost_matrix[row][static_cast<size_t>(col)];
      if (!std::isfinite(pair_cost) || pair_cost >= large_cost) {
        continue;
      }

      const int track_id = track_ids[row];
      const size_t det_idx = valid_detection_indices[static_cast<size_t>(col)];
      applyMeasurement(track_id, detections[det_idx], frame_stamp);
      matched_detection_cols.insert(static_cast<size_t>(col));
      if (isConfirmed(track_id)) {
        output_ids[det_idx] = track_id;
      }
    }

    for (size_t col = 0; col < n_detections; ++col) {
      if (matched_detection_cols.count(col) != 0) {
        continue;
      }
      const size_t det_idx = valid_detection_indices[col];
      const int new_id = createTrack(detections[det_idx], frame_stamp);
      if (isConfirmed(new_id)) {
        output_ids[det_idx] = new_id;
      }
    }

    const std::unordered_map<int, int> merged_track_map = mergeDuplicateTracks();
    if (!merged_track_map.empty()) {
      for (int& id : output_ids) {
        while (true) {
          auto it = merged_track_map.find(id);
          if (it == merged_track_map.end()) {
            break;
          }
          id = it->second;
        }
      }
    }

    return output_ids;
  }

  std::vector<std::tuple<int, geometry_msgs::Pose, std::string>> getLostObjects(
    const ros::Time& now,
    const std::set<int>& active_ids) {
    std::vector<std::tuple<int, geometry_msgs::Pose, std::string>> lost;
    const ros::Time frame_stamp = now.isZero() ? ros::Time::now() : now;

    pruneExpired(frame_stamp);

    for (auto it = objects_.begin(); it != objects_.end(); ) {
      int id = it->first;
      const auto& tracked = it->second;

      if (active_ids.find(id) != active_ids.end()) {
        ++it;
        continue;
      }

      if (tracked.observation_count >= min_observations_ && lost_ids_.count(id) == 0) {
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

  std::string getLabel(int id) const {
    auto it = objects_.find(id);
    return it != objects_.end() ? it->second.label : std::string();
  }

private:
  struct KalmanState {
    Eigen::Matrix<double, 6, 1> x = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> P = Eigen::Matrix<double, 6, 6>::Identity();
    ros::Time stamp;
    bool initialized = false;
  };

  struct Tracked {
    std::deque<geometry_msgs::Point> positions;
    std::deque<std::string> labels;
    geometry_msgs::Pose pose;
    ros::Time last_seen;
    std::string label;
    int observation_count = 0;
    int last_detector_id = -1;
    KalmanState kalman;
  };

  static bool isFinitePoint(const geometry_msgs::Point& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
  }

  static geometry_msgs::Point pointFromState(const Eigen::Matrix<double, 6, 1>& x) {
    geometry_msgs::Point p;
    p.x = x(0);
    p.y = x(1);
    p.z = x(2);
    return p;
  }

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

  static std::vector<int> hungarianSolve(const std::vector<std::vector<double>>& costs) {
    if (costs.empty() || costs.front().empty()) {
      return std::vector<int>();
    }

    const int n = static_cast<int>(costs.size());
    const int m = static_cast<int>(costs.front().size());
    const double inf = 1e18;

    std::vector<double> u(n + 1, 0.0);
    std::vector<double> v(m + 1, 0.0);
    std::vector<int> p(m + 1, 0);
    std::vector<int> way(m + 1, 0);

    for (int i = 1; i <= n; ++i) {
      p[0] = i;
      int j0 = 0;
      std::vector<double> minv(m + 1, inf);
      std::vector<char> used(m + 1, false);

      do {
        used[j0] = true;
        const int i0 = p[j0];
        double delta = inf;
        int j1 = 0;

        for (int j = 1; j <= m; ++j) {
          if (used[j]) {
            continue;
          }

          const double cur = costs[static_cast<size_t>(i0 - 1)][static_cast<size_t>(j - 1)] - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }

        for (int j = 0; j <= m; ++j) {
          if (used[j]) {
            u[p[j]] += delta;
            v[j] -= delta;
          } else {
            minv[j] -= delta;
          }
        }
        j0 = j1;
      } while (p[j0] != 0);

      do {
        const int j1 = way[j0];
        p[j0] = p[j1];
        j0 = j1;
      } while (j0 != 0);
    }

    std::vector<int> assignment(static_cast<size_t>(n), -1);
    for (int j = 1; j <= m; ++j) {
      if (p[j] > 0) {
        assignment[static_cast<size_t>(p[j] - 1)] = j - 1;
      }
    }
    return assignment;
  }

  void pruneExpired(const ros::Time& stamp) {
    if (timeout_ < 0.0) {
      return;
    }

    for (auto it = objects_.begin(); it != objects_.end(); ) {
      const double age_s = std::max(0.0, (stamp - it->second.last_seen).toSec());
      if (age_s > timeout_) {
        lost_ids_.erase(it->first);
        it = objects_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void initKalman(Tracked& tracked, const geometry_msgs::Point& position, const ros::Time& stamp) {
    tracked.kalman.x.setZero();
    tracked.kalman.x(0) = position.x;
    tracked.kalman.x(1) = position.y;
    tracked.kalman.x(2) = position.z;
    tracked.kalman.P.setIdentity();
    tracked.kalman.P.topLeftCorner<3, 3>() *= 0.5;
    tracked.kalman.P.bottomRightCorner<3, 3>() *= 4.0;
    tracked.kalman.stamp = stamp;
    tracked.kalman.initialized = true;
  }

  void predict(Tracked& tracked, const ros::Time& stamp) {
    if (!tracked.kalman.initialized) {
      initKalman(tracked, tracked.pose.position, stamp);
      return;
    }

    double dt = (stamp - tracked.kalman.stamp).toSec();
    if (!std::isfinite(dt)) {
      dt = 0.0;
    }
    dt = std::max(0.0, std::min(1.0, dt));

    Eigen::Matrix<double, 6, 6> F = Eigen::Matrix<double, 6, 6>::Identity();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;

    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    const double q = kf_process_noise_ * kf_process_noise_;

    Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
    for (int axis = 0; axis < 3; ++axis) {
      Q(axis, axis) = 0.25 * dt4 * q;
      Q(axis, axis + 3) = 0.5 * dt3 * q;
      Q(axis + 3, axis) = 0.5 * dt3 * q;
      Q(axis + 3, axis + 3) = dt2 * q;
    }

    tracked.kalman.x = F * tracked.kalman.x;
    tracked.kalman.P = F * tracked.kalman.P * F.transpose() + Q;
    tracked.kalman.stamp = stamp;
  }

  double mahalanobisDistanceSquared(const Tracked& tracked, const geometry_msgs::Point& measurement) const {
    Eigen::Matrix<double, 3, 1> y;
    y(0) = measurement.x - tracked.kalman.x(0);
    y(1) = measurement.y - tracked.kalman.x(1);
    y(2) = measurement.z - tracked.kalman.x(2);

    Eigen::Matrix<double, 3, 3> S = tracked.kalman.P.topLeftCorner<3, 3>();
    const double r = kf_measurement_noise_ * kf_measurement_noise_;
    S += r * Eigen::Matrix<double, 3, 3>::Identity();

    const double det = S.determinant();
    if (!std::isfinite(det) || std::fabs(det) < 1e-9) {
      return std::numeric_limits<double>::infinity();
    }

    const Eigen::Matrix<double, 3, 3> S_inv = S.inverse();
    const double d2 = (y.transpose() * S_inv * y)(0, 0);
    return d2;
  }

  double associationCost(const Tracked& tracked, const Detection& detection) const {
    if (!isFinitePoint(detection.pose.position)) {
      return std::numeric_limits<double>::infinity();
    }

    const bool label_mismatch =
      prefer_label_association_ &&
      !tracked.label.empty() &&
      !detection.label.empty() &&
      tracked.label != detection.label;

    const geometry_msgs::Point predicted = pointFromState(tracked.kalman.x);
    const double dist = euclideanDistance(predicted, detection.pose.position);

    if (radius_ > 0.0 && dist > radius_) {
      return std::numeric_limits<double>::infinity();
    }
    if (max_update_jump_ > 0.0 && dist > max_update_jump_) {
      return std::numeric_limits<double>::infinity();
    }

    const double d2 = mahalanobisDistanceSquared(tracked, detection.pose.position);
    if (!std::isfinite(d2) || d2 > mahalanobis_gate_) {
      return std::numeric_limits<double>::infinity();
    }

    double cost = std::sqrt(std::max(0.0, d2));
    if (label_mismatch) {
      cost += 2.0;
    }
    if (detection.detector_id >= 0 && tracked.last_detector_id >= 0 &&
        detection.detector_id != tracked.last_detector_id) {
      cost += 1.5;
    }
    return cost;
  }

  void updateLabel(Tracked& tracked, const std::string& label) {
    if (label.empty()) {
      return;
    }

    tracked.labels.push_back(label);
    if (tracked.labels.size() > history_size_) {
      tracked.labels.pop_front();
    }

    std::unordered_map<std::string, int> counts;
    counts.reserve(tracked.labels.size());
    for (const std::string& item : tracked.labels) {
      counts[item]++;
    }

    int best_count = -1;
    std::string best_label = tracked.label;
    for (const auto& entry : counts) {
      if (entry.second > best_count ||
          (entry.second == best_count && entry.first == tracked.label)) {
        best_count = entry.second;
        best_label = entry.first;
      }
    }
    if (best_count > 0) {
      tracked.label = best_label;
    }
  }

  void applyMeasurement(int track_id, const Detection& detection, const ros::Time& stamp) {
    auto it = objects_.find(track_id);
    if (it == objects_.end()) {
      return;
    }

    Tracked& tracked = it->second;
    predict(tracked, stamp);

    const Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Identity();
    Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;
    H(2, 2) = 1.0;

    Eigen::Matrix<double, 3, 1> z;
    z(0) = detection.pose.position.x;
    z(1) = detection.pose.position.y;
    z(2) = detection.pose.position.z;
    const Eigen::Matrix<double, 3, 1> y = z - H * tracked.kalman.x;

    Eigen::Matrix<double, 3, 3> R = Eigen::Matrix<double, 3, 3>::Identity();
    R *= kf_measurement_noise_ * kf_measurement_noise_;
    const Eigen::Matrix<double, 3, 3> S = H * tracked.kalman.P * H.transpose() + R;

    const double det = S.determinant();
    if (std::isfinite(det) && std::fabs(det) > 1e-9) {
      const Eigen::Matrix<double, 6, 3> K = tracked.kalman.P * H.transpose() * S.inverse();
      tracked.kalman.x = tracked.kalman.x + K * y;
      tracked.kalman.P = (I - K * H) * tracked.kalman.P;
    } else {
      tracked.kalman.x(0) = detection.pose.position.x;
      tracked.kalman.x(1) = detection.pose.position.y;
      tracked.kalman.x(2) = detection.pose.position.z;
    }

    tracked.kalman.stamp = stamp;
    tracked.last_seen = stamp;
    tracked.observation_count++;
    if (detection.detector_id >= 0) {
      tracked.last_detector_id = detection.detector_id;
    }
    tracked.pose.orientation = detection.pose.orientation;

    tracked.positions.push_back(pointFromState(tracked.kalman.x));
    if (tracked.positions.size() > history_size_) {
      tracked.positions.pop_front();
    }
    const geometry_msgs::Point median = medianPoint(tracked.positions);
    if (tracked.observation_count == 1) {
      tracked.pose.position = median;
    } else {
      tracked.pose.position.x = tracked.pose.position.x + smoothing_alpha_ * (median.x - tracked.pose.position.x);
      tracked.pose.position.y = tracked.pose.position.y + smoothing_alpha_ * (median.y - tracked.pose.position.y);
      tracked.pose.position.z = tracked.pose.position.z + smoothing_alpha_ * (median.z - tracked.pose.position.z);
    }

    updateLabel(tracked, detection.label);
    lost_ids_.erase(track_id);
  }

  int resolveNewTrackId(int detector_id) {
    if (detector_id >= 0 && detector_id < 10000 && objects_.count(detector_id) == 0) {
      return detector_id;
    }
    while (objects_.count(next_internal_id_) != 0) {
      ++next_internal_id_;
    }
    return next_internal_id_++;
  }

  int createTrack(const Detection& detection, const ros::Time& stamp) {
    const int id = resolveNewTrackId(detection.detector_id);
    Tracked tracked;
    tracked.pose = detection.pose;
    tracked.last_seen = stamp;
    tracked.last_detector_id = detection.detector_id;
    initKalman(tracked, detection.pose.position, stamp);
    objects_[id] = tracked;
    applyMeasurement(id, detection, stamp);
    return id;
  }

  bool isConfirmed(int id) const {
    const auto it = objects_.find(id);
    return it != objects_.end() && it->second.observation_count >= min_observations_;
  }

  std::unordered_map<int, int> mergeDuplicateTracks() {
    std::unordered_map<int, int> merged;
    if (track_merge_radius_ <= 0.0 || objects_.size() < 2) {
      return merged;
    }

    bool merged_any = false;
    do {
      merged_any = false;

      std::vector<int> ids;
      ids.reserve(objects_.size());
      for (const auto& entry : objects_) {
        ids.push_back(entry.first);
      }
      std::sort(ids.begin(), ids.end());

      for (size_t i = 0; i < ids.size(); ++i) {
        auto keep_it = objects_.find(ids[i]);
        if (keep_it == objects_.end()) {
          continue;
        }

        for (size_t j = i + 1; j < ids.size(); ++j) {
          auto other_it = objects_.find(ids[j]);
          if (other_it == objects_.end()) {
            continue;
          }

          const Tracked& a = keep_it->second;
          const Tracked& b = other_it->second;

          if (!a.label.empty() && !b.label.empty() && a.label != b.label) {
            continue;
          }

          const double dist = euclideanDistance(a.pose.position, b.pose.position);
          if (dist > track_merge_radius_) {
            continue;
          }

          int keep_id = keep_it->first;
          int remove_id = other_it->first;
          if (b.observation_count > a.observation_count ||
              (b.observation_count == a.observation_count && b.last_seen > a.last_seen) ||
              (b.observation_count == a.observation_count && b.last_seen == a.last_seen && b.last_detector_id >= 0 && a.last_detector_id < 0)) {
            keep_id = other_it->first;
            remove_id = keep_it->first;
          }

          auto keep_it_mut = objects_.find(keep_id);
          auto remove_it_mut = objects_.find(remove_id);
          if (keep_it_mut == objects_.end() || remove_it_mut == objects_.end()) {
            continue;
          }

          Tracked& keep_track = keep_it_mut->second;
          const Tracked& remove_track = remove_it_mut->second;

          keep_track.observation_count += remove_track.observation_count;
          keep_track.last_seen = std::max(keep_track.last_seen, remove_track.last_seen);
          if (keep_track.last_detector_id < 0 && remove_track.last_detector_id >= 0) {
            keep_track.last_detector_id = remove_track.last_detector_id;
          }

          for (const auto& p : remove_track.positions) {
            keep_track.positions.push_back(p);
          }
          while (keep_track.positions.size() > history_size_) {
            keep_track.positions.pop_front();
          }

          for (const auto& label : remove_track.labels) {
            keep_track.labels.push_back(label);
          }
          while (keep_track.labels.size() > history_size_) {
            keep_track.labels.pop_front();
          }
          updateLabel(keep_track, remove_track.label);

          if (!keep_track.positions.empty()) {
            keep_track.pose.position = medianPoint(keep_track.positions);
          }

          lost_ids_.erase(remove_id);
          objects_.erase(remove_id);
          merged[remove_id] = keep_id;
          merged_any = true;
          break;
        }
        if (merged_any) {
          break;
        }
      }
    } while (merged_any);

    return merged;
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
  double kf_measurement_noise_ = 0.6;
  double kf_process_noise_ = 1.5;
  double mahalanobis_gate_ = 14.16;
  double track_merge_radius_ = 0.75;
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
