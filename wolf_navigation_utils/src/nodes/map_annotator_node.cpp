#include <ros/ros.h>
#include <ros/names.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <visualization_msgs/Marker.h>

#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <wolf_controller_utils/tools.h>
#include <wolf_msgs/ImageOverlay.h>
#include <wolf_msgs/ImageOverlayArray.h>
#include <wolf_msgs/MapAnnotations.h>
#include <wolf_msgs/ObjectArray.h>
#include <wolf_navigation_utils/common/gps_map_converter.h>
#include <wolf_navigation_utils/common/map_annotator.h>

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

namespace
{
// Globals
std::string tf_prefix;
std::string map_frame;
std::string utm_frame;
std::string depth_topic;
std::string camera_info_topic;
std::string bb_topic;
std::string gps_topic;
std::string image_topic;

double score_th = 0.8;
double lost_object_timeout = -1.0;
double duplicate_radius = 3.0;
double depth_min_m = 0.1;
double depth_max_m = 10.0;
double max_depth_age_s = 0.5;
double fallback_hfov_deg = 87.0;
double fallback_vfov_deg = 58.0;
double fallback_ground_z_m = 0.0;
double fallback_range_m = 5.0;
int depth_min_valid_samples = 12;
double depth_bbox_inner_ratio = 0.6;
double depth_outlier_sigma = 2.5;
double detection_merge_radius_m = 0.75;
bool detection_merge_require_same_label = true;
int min_observations = 1;
double tracker_max_update_jump_m = 1.5;
double tracker_smoothing_alpha = 0.35;
bool tracker_prefer_label_association = true;
double tracker_kf_measurement_noise_m = 0.6;
double tracker_kf_process_noise_m = 1.5;
double tracker_mahalanobis_gate = 14.16;
double tracker_merge_radius_m = 0.75;
bool publish_markers = true;
bool publish_image_overlays = true;
bool use_synchronizer = false;
bool enable_depthless_fallback = true;
bool process_on_bbox = false;
bool save_debug_crops = false;
double max_rgb_bb_age_s = 0.0;
std::string debug_crops_dir = "/tmp";
std::string c2_robot_id;

std::vector<std::string> white_list;
std::unordered_set<int> saved_ids;

ros::Publisher map_annotations_pub;
ros::Publisher map_annotations_c2_pub;
ros::Publisher marker_pub;
ros::Publisher image_overlay_pub;
ros::Publisher image_overlay_c2_pub;
wolf_navigation_utils::GpsMapConverter::Ptr gps_map_converter;
wolf_msgs::MapAnnotations map_annotations_out;
ObjectTracker tracker;
tf2_ros::Buffer* tf_buffer_ptr = nullptr;

sensor_msgs::Image::ConstPtr last_depth;
sensor_msgs::CameraInfo::ConstPtr last_camera_info;
wolf_msgs::ObjectArray::ConstPtr last_bb;
sensor_msgs::Image::ConstPtr last_image;
ros::Time last_processed_bb_stamp;
uint32_t last_processed_bb_seq = std::numeric_limits<uint32_t>::max();

struct CameraIntrinsics
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  std::string frame_id;
};

constexpr double kPi = 3.14159265358979323846;

template <class Container>
bool contains(const Container& container, const typename Container::value_type& element)
{
  return std::find(container.begin(), container.end(), element) != container.end();
}

double computeMedian(std::vector<double> values)
{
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

std::string applyTfPrefixToFrame(const std::string& frame)
{
  if (frame.empty()) {
    return frame;
  }

  std::string normalized = frame;
  if (!normalized.empty() && normalized.front() == '/') {
    normalized.erase(0, 1);
  }

  std::string normalized_prefix = tf_prefix;
  if (!normalized_prefix.empty() && normalized_prefix.front() == '/') {
    normalized_prefix.erase(0, 1);
  }

  if (!normalized_prefix.empty() && normalized.rfind(normalized_prefix, 0) == 0) {
    return normalized;
  }

  return normalized_prefix + normalized;
}

std::string normalizeRobotId(std::string robot_id)
{
  while (!robot_id.empty() && robot_id.front() == '/') {
    robot_id.erase(robot_id.begin());
  }
  while (!robot_id.empty() && robot_id.back() == '/') {
    robot_id.pop_back();
  }
  return robot_id;
}

void publishMarker(int id, const geometry_msgs::Pose& pose, const std::string& label, bool is_active, const std::string& frame)
{
  const double timeout = (lost_object_timeout > 0.0) ? lost_object_timeout : 0.0;

  visualization_msgs::Marker marker;
  marker.header.frame_id = frame;
  marker.header.stamp = ros::Time::now();
  marker.ns = "detected_objects";
  marker.id = id;
  marker.type = visualization_msgs::Marker::SPHERE;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose = pose;
  marker.scale.x = marker.scale.y = marker.scale.z = 0.2;
  marker.color.a = 1.0;
  marker.color.r = is_active ? 0.0 : 1.0;
  marker.color.g = is_active ? 1.0 : 0.0;
  marker.color.b = 0.0;
  marker.lifetime = ros::Duration(timeout);
  marker_pub.publish(marker);

  visualization_msgs::Marker label_marker;
  label_marker.header = marker.header;
  label_marker.ns = "detected_objects_labels";
  label_marker.id = 10000 + id;
  label_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  label_marker.action = visualization_msgs::Marker::ADD;
  label_marker.pose = pose;
  label_marker.pose.position.z += 0.4;
  label_marker.scale.z = 0.3;
  label_marker.color.a = 1.0;
  label_marker.color.r = label_marker.color.g = label_marker.color.b = 1.0;
  label_marker.text = label + "_" + std::to_string(id);
  label_marker.lifetime = marker.lifetime;
  marker_pub.publish(label_marker);
}

bool readDepthMetersAtPixel(const sensor_msgs::Image::ConstPtr& depth_msg, int u, int v, double* depth_m)
{
  if (!depth_msg || !depth_m) {
    return false;
  }

  if (u < 0 || v < 0 || u >= static_cast<int>(depth_msg->width) || v >= static_cast<int>(depth_msg->height)) {
    return false;
  }

  const auto& encoding = depth_msg->encoding;
  double depth_value = std::numeric_limits<double>::quiet_NaN();

  if (encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
      encoding == sensor_msgs::image_encodings::MONO16) {
    const auto* row = reinterpret_cast<const uint16_t*>(&depth_msg->data[v * depth_msg->step]);
    const uint16_t raw_mm = row[u];
    if (raw_mm == 0) {
      return false;
    }
    depth_value = static_cast<double>(raw_mm) * 0.001;
  } else if (encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
    const auto* row = reinterpret_cast<const float*>(&depth_msg->data[v * depth_msg->step]);
    depth_value = static_cast<double>(row[u]);
    if (!std::isfinite(depth_value) || depth_value <= 0.0) {
      return false;
    }
  } else {
    ROS_WARN_STREAM_THROTTLE(2.0, "Unsupported depth encoding for map annotator: " << encoding);
    return false;
  }

  if (!std::isfinite(depth_value) || depth_value < depth_min_m || depth_value > depth_max_m) {
    return false;
  }

  *depth_m = depth_value;
  return true;
}

bool estimateDepthFromBoundingBox(const sensor_msgs::Image::ConstPtr& depth_msg,
                                  const wolf_msgs::Object& box,
                                  int rgb_width,
                                  int rgb_height,
                                  double* depth_m)
{
  if (!depth_msg || !depth_m || rgb_width <= 0 || rgb_height <= 0 || depth_msg->width == 0 || depth_msg->height == 0) {
    return false;
  }

  const int center_x = static_cast<int>(std::round(box.centroid[0]));
  const int center_y = static_cast<int>(std::round(box.centroid[1]));
  const int box_width = std::max(1, static_cast<int>(std::round(box.size[0])));
  const int box_height = std::max(1, static_cast<int>(std::round(box.size[1])));

  const int xmin_rgb = std::max(0, center_x - box_width / 2);
  const int xmax_rgb = std::min(rgb_width - 1, center_x + box_width / 2);
  const int ymin_rgb = std::max(0, center_y - box_height / 2);
  const int ymax_rgb = std::min(rgb_height - 1, center_y + box_height / 2);

  if (xmin_rgb > xmax_rgb || ymin_rgb > ymax_rgb) {
    return false;
  }

  const double sx = static_cast<double>(depth_msg->width) / static_cast<double>(rgb_width);
  const double sy = static_cast<double>(depth_msg->height) / static_cast<double>(rgb_height);
  const int depth_width = static_cast<int>(depth_msg->width);
  const int depth_height = static_cast<int>(depth_msg->height);

  auto clampDepthX = [depth_width](int x) -> int {
    return std::max(0, std::min(depth_width - 1, x));
  };
  auto clampDepthY = [depth_height](int y) -> int {
    return std::max(0, std::min(depth_height - 1, y));
  };

  auto rgbRectToDepth = [&](int rxmin, int rxmax, int rymin, int rymax,
                            int* dxmin, int* dxmax, int* dymin, int* dymax) {
    *dxmin = clampDepthX(static_cast<int>(std::floor(rxmin * sx)));
    *dxmax = clampDepthX(static_cast<int>(std::ceil((rxmax + 1) * sx) - 1));
    *dymin = clampDepthY(static_cast<int>(std::floor(rymin * sy)));
    *dymax = clampDepthY(static_cast<int>(std::ceil((rymax + 1) * sy) - 1));
  };

  std::vector<double> samples;
  samples.reserve(160);

  auto collectSamples = [&](int dxmin, int dxmax, int dymin, int dymax) {
    if (dxmin > dxmax || dymin > dymax) {
      return;
    }

    const int width = dxmax - dxmin + 1;
    const int height = dymax - dymin + 1;
    const int step_x = std::max(1, width / 20);
    const int step_y = std::max(1, height / 20);

    for (int v = dymin; v <= dymax; v += step_y) {
      for (int u = dxmin; u <= dxmax; u += step_x) {
        double sample_depth = 0.0;
        if (readDepthMetersAtPixel(depth_msg, u, v, &sample_depth)) {
          samples.push_back(sample_depth);
        }
      }
    }
  };

  const double inner_ratio = std::max(0.1, std::min(1.0, depth_bbox_inner_ratio));
  const int inner_width = std::max(1, static_cast<int>(std::round((xmax_rgb - xmin_rgb + 1) * inner_ratio)));
  const int inner_height = std::max(1, static_cast<int>(std::round((ymax_rgb - ymin_rgb + 1) * inner_ratio)));
  const int inner_xmin_rgb = std::max(0, center_x - inner_width / 2);
  const int inner_xmax_rgb = std::min(rgb_width - 1, center_x + inner_width / 2);
  const int inner_ymin_rgb = std::max(0, center_y - inner_height / 2);
  const int inner_ymax_rgb = std::min(rgb_height - 1, center_y + inner_height / 2);

  int inner_xmin_depth = 0;
  int inner_xmax_depth = 0;
  int inner_ymin_depth = 0;
  int inner_ymax_depth = 0;
  rgbRectToDepth(
    inner_xmin_rgb,
    inner_xmax_rgb,
    inner_ymin_rgb,
    inner_ymax_rgb,
    &inner_xmin_depth,
    &inner_xmax_depth,
    &inner_ymin_depth,
    &inner_ymax_depth);
  collectSamples(inner_xmin_depth, inner_xmax_depth, inner_ymin_depth, inner_ymax_depth);

  const int min_samples = std::max(1, depth_min_valid_samples);
  if (static_cast<int>(samples.size()) < min_samples && inner_ratio < 0.999) {
    int full_xmin_depth = 0;
    int full_xmax_depth = 0;
    int full_ymin_depth = 0;
    int full_ymax_depth = 0;
    rgbRectToDepth(
      xmin_rgb,
      xmax_rgb,
      ymin_rgb,
      ymax_rgb,
      &full_xmin_depth,
      &full_xmax_depth,
      &full_ymin_depth,
      &full_ymax_depth);
    collectSamples(full_xmin_depth, full_xmax_depth, full_ymin_depth, full_ymax_depth);
  }

  if (samples.empty()) {
    const int center_u_depth = clampDepthX(static_cast<int>(center_x * sx));
    const int center_v_depth = clampDepthY(static_cast<int>(center_y * sy));
    double center_depth = 0.0;
    if (readDepthMetersAtPixel(depth_msg, center_u_depth, center_v_depth, &center_depth)) {
      *depth_m = center_depth;
      return true;
    }
    return false;
  }

  const double raw_median = computeMedian(samples);
  if (!std::isfinite(raw_median)) {
    return false;
  }

  std::vector<double> deviations;
  deviations.reserve(samples.size());
  for (const double value : samples) {
    deviations.push_back(std::fabs(value - raw_median));
  }

  const double mad = computeMedian(deviations);
  const double sigma = std::isfinite(mad) ? 1.4826 * mad : 0.0;
  std::vector<double> filtered_samples;
  filtered_samples.reserve(samples.size());

  if (sigma > 1e-6 && depth_outlier_sigma > 0.0) {
    const double threshold = depth_outlier_sigma * sigma;
    for (const double value : samples) {
      if (std::fabs(value - raw_median) <= threshold) {
        filtered_samples.push_back(value);
      }
    }
  }

  if (filtered_samples.size() < static_cast<size_t>(std::max(1, min_samples / 2))) {
    filtered_samples = samples;
  }

  const double robust_depth = computeMedian(filtered_samples);
  if (!std::isfinite(robust_depth)) {
    return false;
  }

  *depth_m = robust_depth;
  return true;
}

bool resolveCameraIntrinsics(const sensor_msgs::CameraInfo::ConstPtr& camera_info_msg,
                             const sensor_msgs::Image::ConstPtr& image_msg,
                             const sensor_msgs::Image::ConstPtr& depth_msg,
                             CameraIntrinsics* intrinsics)
{
  if (!intrinsics || !image_msg) {
    return false;
  }

  if (camera_info_msg &&
      camera_info_msg->K[0] > 0.0 &&
      camera_info_msg->K[4] > 0.0) {
    intrinsics->fx = camera_info_msg->K[0];
    intrinsics->fy = camera_info_msg->K[4];
    intrinsics->cx = camera_info_msg->K[2];
    intrinsics->cy = camera_info_msg->K[5];

    if (!camera_info_msg->header.frame_id.empty()) {
      intrinsics->frame_id = camera_info_msg->header.frame_id;
    } else if (depth_msg && !depth_msg->header.frame_id.empty()) {
      intrinsics->frame_id = depth_msg->header.frame_id;
    } else {
      intrinsics->frame_id = image_msg->header.frame_id;
    }
    return true;
  }

  const int width = static_cast<int>(image_msg->width);
  const int height = static_cast<int>(image_msg->height);
  if (width <= 1 || height <= 1) {
    return false;
  }

  const double hfov_rad = fallback_hfov_deg * kPi / 180.0;
  const double vfov_rad = fallback_vfov_deg * kPi / 180.0;

  if (hfov_rad <= 0.0 || hfov_rad >= kPi || vfov_rad <= 0.0 || vfov_rad >= kPi) {
    return false;
  }

  intrinsics->fx = static_cast<double>(width) / (2.0 * std::tan(hfov_rad * 0.5));
  intrinsics->fy = static_cast<double>(height) / (2.0 * std::tan(vfov_rad * 0.5));
  intrinsics->cx = (static_cast<double>(width) - 1.0) * 0.5;
  intrinsics->cy = (static_cast<double>(height) - 1.0) * 0.5;

  if (depth_msg && !depth_msg->header.frame_id.empty()) {
    intrinsics->frame_id = depth_msg->header.frame_id;
  } else {
    intrinsics->frame_id = image_msg->header.frame_id;
  }

  return intrinsics->fx > 0.0 && intrinsics->fy > 0.0;
}

bool estimateMapPoseFromDepth(const wolf_msgs::Object& box,
                              const sensor_msgs::Image::ConstPtr& image_msg,
                              const sensor_msgs::Image::ConstPtr& depth_msg,
                              const CameraIntrinsics& intrinsics,
                              tf2_ros::Buffer& tf_buffer,
                              geometry_msgs::PoseStamped* map_pose_out)
{
  if (!image_msg || !depth_msg || !map_pose_out) {
    return false;
  }

  const int u = std::max(0, std::min(static_cast<int>(image_msg->width) - 1, static_cast<int>(std::round(box.centroid[0]))));
  const int v = std::max(0, std::min(static_cast<int>(image_msg->height) - 1, static_cast<int>(std::round(box.centroid[1]))));

  double depth_m = 0.0;
  if (!estimateDepthFromBoundingBox(depth_msg, box, static_cast<int>(image_msg->width), static_cast<int>(image_msg->height), &depth_m)) {
    return false;
  }

  geometry_msgs::PoseStamped camera_pose;
  camera_pose.header.stamp = image_msg->header.stamp;
  camera_pose.header.frame_id = intrinsics.frame_id;
  camera_pose.pose.orientation.w = 1.0;
  camera_pose.pose.position.x = (static_cast<double>(u) - intrinsics.cx) * depth_m / intrinsics.fx;
  camera_pose.pose.position.y = (static_cast<double>(v) - intrinsics.cy) * depth_m / intrinsics.fy;
  camera_pose.pose.position.z = depth_m;

  try {
    *map_pose_out = tf_buffer.transform<geometry_msgs::PoseStamped>(camera_pose, map_frame, ros::Duration(1.0));
  } catch (const tf2::TransformException& ex) {
    ROS_WARN_STREAM_THROTTLE(1.0, "TF transform failed from depth estimate: " << ex.what());
    return false;
  }

  return true;
}

bool estimateMapPoseFromFovRay(const wolf_msgs::Object& box,
                               const sensor_msgs::Image::ConstPtr& image_msg,
                               const CameraIntrinsics& intrinsics,
                               tf2_ros::Buffer& tf_buffer,
                               geometry_msgs::PoseStamped* map_pose_out)
{
  if (!image_msg || !map_pose_out) {
    return false;
  }

  const int u = std::max(0, std::min(static_cast<int>(image_msg->width) - 1, static_cast<int>(std::round(box.centroid[0]))));
  const int v = std::max(0, std::min(static_cast<int>(image_msg->height) - 1, static_cast<int>(std::round(box.centroid[1]))));

  const double ray_x = (static_cast<double>(u) - intrinsics.cx) / intrinsics.fx;
  const double ray_y = (static_cast<double>(v) - intrinsics.cy) / intrinsics.fy;

  geometry_msgs::PointStamped origin_camera;
  origin_camera.header.frame_id = intrinsics.frame_id;
  origin_camera.header.stamp = image_msg->header.stamp;
  origin_camera.point.x = 0.0;
  origin_camera.point.y = 0.0;
  origin_camera.point.z = 0.0;

  geometry_msgs::PointStamped ray_camera = origin_camera;
  ray_camera.point.x = ray_x;
  ray_camera.point.y = ray_y;
  ray_camera.point.z = 1.0;

  geometry_msgs::PointStamped origin_map;
  geometry_msgs::PointStamped ray_map;
  try {
    origin_map = tf_buffer.transform<geometry_msgs::PointStamped>(origin_camera, map_frame, ros::Duration(1.0));
    ray_map = tf_buffer.transform<geometry_msgs::PointStamped>(ray_camera, map_frame, ros::Duration(1.0));
  } catch (const tf2::TransformException& ex) {
    ROS_WARN_STREAM_THROTTLE(1.0, "TF transform failed from FOV fallback: " << ex.what());
    return false;
  }

  const double dir_x = ray_map.point.x - origin_map.point.x;
  const double dir_y = ray_map.point.y - origin_map.point.y;
  const double dir_z = ray_map.point.z - origin_map.point.z;
  const double dir_norm = std::sqrt(dir_x * dir_x + dir_y * dir_y + dir_z * dir_z);
  if (dir_norm < 1e-6) {
    return false;
  }

  double t = std::numeric_limits<double>::quiet_NaN();
  if (std::fabs(dir_z) > 1e-6) {
    t = (fallback_ground_z_m - origin_map.point.z) / dir_z;
  }

  if (!std::isfinite(t) || t <= 0.0) {
    if (fallback_range_m <= 0.0) {
      return false;
    }
    t = fallback_range_m / dir_norm;
  }

  map_pose_out->header.frame_id = map_frame;
  map_pose_out->header.stamp = image_msg->header.stamp;
  map_pose_out->pose.orientation.w = 1.0;
  map_pose_out->pose.position.x = origin_map.point.x + t * dir_x;
  map_pose_out->pose.position.y = origin_map.point.y + t * dir_y;
  map_pose_out->pose.position.z = origin_map.point.z + t * dir_z;

  return true;
}

sensor_msgs::Image::ConstPtr getDepthForStamp(const ros::Time& image_stamp)
{
  if (!last_depth) {
    return sensor_msgs::Image::ConstPtr();
  }

  if (max_depth_age_s <= 0.0 || image_stamp.isZero() || last_depth->header.stamp.isZero()) {
    return last_depth;
  }

  const double dt = std::fabs((image_stamp - last_depth->header.stamp).toSec());
  if (dt <= max_depth_age_s) {
    return last_depth;
  }

  ROS_WARN_STREAM_THROTTLE(2.0, "Depth message is stale by " << dt << "s (limit " << max_depth_age_s
                                                              << "s), using FOV fallback when enabled.");
  return sensor_msgs::Image::ConstPtr();
}

bool areRgbAndBbCloseEnough(const ros::Time& bb_stamp, const ros::Time& image_stamp)
{
  if (max_rgb_bb_age_s <= 0.0 || bb_stamp.isZero() || image_stamp.isZero()) {
    return true;
  }

  const double dt = std::fabs((bb_stamp - image_stamp).toSec());
  if (dt <= max_rgb_bb_age_s) {
    return true;
  }

  ROS_WARN_STREAM_THROTTLE(2.0, "Skipping detection processing because RGB and bbox are too far apart: "
                                << dt << "s (limit " << max_rgb_bb_age_s << "s).");
  return false;
}

bool isAlreadyProcessed(const wolf_msgs::ObjectArray::ConstPtr& bb_msg)
{
  if (!bb_msg) {
    return false;
  }
  if (bb_msg->header.stamp.isZero() || bb_msg->header.seq == 0u) {
    // Some detector pipelines do not populate header reliably.
    // In this case, deduplication based on header would suppress valid updates.
    return false;
  }
  return bb_msg->header.seq == last_processed_bb_seq &&
         bb_msg->header.stamp == last_processed_bb_stamp;
}

void markProcessed(const wolf_msgs::ObjectArray::ConstPtr& bb_msg)
{
  if (!bb_msg) {
    return;
  }
  last_processed_bb_seq = bb_msg->header.seq;
  last_processed_bb_stamp = bb_msg->header.stamp;
}

void processDetection(const wolf_msgs::ObjectArray::ConstPtr& bb_msg,
                      const sensor_msgs::Image::ConstPtr& image_msg,
                      const sensor_msgs::Image::ConstPtr& depth_msg,
                      const sensor_msgs::CameraInfo::ConstPtr& camera_info_msg,
                      tf2_ros::Buffer& tf_buffer)
{
  if (!bb_msg || !image_msg) {
    return;
  }

  CameraIntrinsics intrinsics;
  if (!resolveCameraIntrinsics(camera_info_msg, image_msg, depth_msg, &intrinsics)) {
    ROS_WARN_STREAM_THROTTLE(2.0, "Cannot resolve camera intrinsics. Set camera_info_topic or fallback FOV params.");
    return;
  }

  intrinsics.frame_id = applyTfPrefixToFrame(intrinsics.frame_id);
  if (intrinsics.frame_id.empty()) {
    ROS_WARN_STREAM_THROTTLE(2.0, "Camera frame_id is empty, cannot localize detections.");
    return;
  }

  std::set<int> currently_detected;
  map_annotations_out.annotations.clear();
  wolf_msgs::ImageOverlayArray overlay_array;
  struct CandidateDetection
  {
    ObjectTracker::Detection detection;
    const wolf_msgs::Object* box = nullptr;
    float score = 0.0f;
  };
  std::vector<CandidateDetection> detection_candidates;
  detection_candidates.reserve(bb_msg->array.size());

  const ros::Time tracker_stamp =
    !bb_msg->header.stamp.isZero() ? bb_msg->header.stamp :
    (!image_msg->header.stamp.isZero() ? image_msg->header.stamp : ros::Time::now());

  bool overlay_enabled = publish_image_overlays;
  cv_bridge::CvImagePtr cv_ptr;
  if (overlay_enabled) {
    try {
      cv_ptr = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception& e) {
      ROS_WARN_STREAM_THROTTLE(2.0, "CV bridge error for overlays (continuing without overlays): " << e.what());
      overlay_enabled = false;
    }
  }

  for (const auto& box : bb_msg->array) {
    if (!white_list.empty() && !contains(white_list, box.type)) {
      continue;
    }
    if (box.score < score_th) {
      continue;
    }

    geometry_msgs::PoseStamped map_pose;
    bool has_map_pose = false;

    if (depth_msg) {
      has_map_pose = estimateMapPoseFromDepth(box, image_msg, depth_msg, intrinsics, tf_buffer, &map_pose);
    }

    if (!has_map_pose && enable_depthless_fallback) {
      has_map_pose = estimateMapPoseFromFovRay(box, image_msg, intrinsics, tf_buffer, &map_pose);
      if (has_map_pose) {
        ROS_WARN_STREAM_THROTTLE(2.0, "Depth missing/invalid for detection; using FOV pose fallback.");
      }
    }

    if (!has_map_pose) {
      continue;
    }

    ObjectTracker::Detection detection;
    detection.detector_id = box.id;
    detection.pose = map_pose.pose;
    detection.label = box.type;
    CandidateDetection candidate;
    candidate.detection = detection;
    candidate.box = &box;
    candidate.score = box.score;
    detection_candidates.push_back(candidate);
  }

  std::vector<CandidateDetection> filtered_candidates;
  if (detection_merge_radius_m > 0.0 && detection_candidates.size() > 1) {
    std::vector<size_t> order;
    order.reserve(detection_candidates.size());
    for (size_t i = 0; i < detection_candidates.size(); ++i) {
      order.push_back(i);
    }
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
      return detection_candidates[a].score > detection_candidates[b].score;
    });

    for (const size_t idx : order) {
      const CandidateDetection& candidate = detection_candidates[idx];
      bool merged = false;
      for (auto& kept : filtered_candidates) {
        if (detection_merge_require_same_label &&
            !candidate.detection.label.empty() &&
            !kept.detection.label.empty() &&
            candidate.detection.label != kept.detection.label) {
          continue;
        }

        const double dx = candidate.detection.pose.position.x - kept.detection.pose.position.x;
        const double dy = candidate.detection.pose.position.y - kept.detection.pose.position.y;
        const double dz = candidate.detection.pose.position.z - kept.detection.pose.position.z;
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (dist <= detection_merge_radius_m) {
          merged = true;
          if (candidate.score > kept.score) {
            kept = candidate;
          }
          break;
        }
      }

      if (!merged) {
        filtered_candidates.push_back(candidate);
      }
    }
  } else {
    filtered_candidates = detection_candidates;
  }

  std::vector<ObjectTracker::Detection> tracker_detections;
  std::vector<const wolf_msgs::Object*> tracker_source_boxes;
  tracker_detections.reserve(filtered_candidates.size());
  tracker_source_boxes.reserve(filtered_candidates.size());
  for (const auto& candidate : filtered_candidates) {
    tracker_detections.push_back(candidate.detection);
    tracker_source_boxes.push_back(candidate.box);
  }

  const std::vector<int> tracked_ids = tracker.updateBatch(tracker_detections, tracker_stamp);
  for (size_t i = 0; i < tracked_ids.size(); ++i) {
    const int tracked_id = tracked_ids[i];
    if (tracked_id == -1) {
      continue;
    }

    const wolf_msgs::Object& box = *tracker_source_boxes[i];
    const std::string tracked_label = tracker.getLabel(tracked_id);
    const std::string object_label = tracked_label.empty() ? box.type : tracked_label;
    currently_detected.insert(tracked_id);

    wolf_msgs::MapAnnotation annotation;
    annotation.pose = tracker.getPose(tracked_id);
    annotation.id = tracked_id;
    annotation.type = object_label;
    annotation.score = box.score;

    double lat = 0.0;
    double lon = 0.0;
    double yaw = 0.0;
    if (gps_map_converter->isGpsEnabled()) {
      gps_map_converter->mapToGps(annotation.pose, lat, lon, yaw);
    }
    annotation.lat = lat;
    annotation.lon = lon;

    map_annotations_out.annotations.push_back(annotation);

    if (publish_markers) {
      publishMarker(tracked_id, annotation.pose, object_label, true, map_frame);
    }

    if (overlay_enabled && cv_ptr) {
      int x = static_cast<int>(box.centroid[0] - box.size[0] / 2.0f);
      int y = static_cast<int>(box.centroid[1] - box.size[1] / 2.0f);
      int w = static_cast<int>(box.size[0]);
      int h = static_cast<int>(box.size[1]);

      x = std::max(0, x);
      y = std::max(0, y);
      w = std::min(cv_ptr->image.cols - x, w);
      h = std::min(cv_ptr->image.rows - y, h);

      if (w <= 0 || h <= 0) {
        ROS_WARN_STREAM("Invalid crop size for overlay image (ID " << tracked_id << "), skipping.");
        continue;
      }

      cv::Mat cropped = cv_ptr->image(cv::Rect(x, y, w, h));

      const int min_size = 32;
      if (cropped.cols < min_size || cropped.rows < min_size) {
        const int new_w = std::max(min_size, cropped.cols);
        const int new_h = std::max(min_size, cropped.rows);
        cv::resize(cropped, cropped, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
      }

      if (cropped.empty() || cropped.cols == 0 || cropped.rows == 0) {
        ROS_WARN_STREAM("Cropped image is empty for ID " << tracked_id << ", skipping.");
        continue;
      }

      cv::Mat converted;
      cv::cvtColor(cropped, converted, cv::COLOR_BGR2RGBA);
      if (converted.empty() || converted.cols == 0 || converted.rows == 0) {
        ROS_WARN_STREAM("Converted overlay image is empty for ID " << tracked_id << ", skipping.");
        continue;
      }

      cv_bridge::CvImage out_msg;
      out_msg.header = image_msg->header;
      out_msg.encoding = sensor_msgs::image_encodings::RGBA8;
      out_msg.image = converted;

      sensor_msgs::Image ros_image;
      out_msg.toImageMsg(ros_image);
      if (ros_image.width == 0 || ros_image.height == 0 || ros_image.data.empty()) {
        ROS_WARN_STREAM("ROS overlay image has invalid dimensions for ID " << tracked_id << ", skipping.");
        continue;
      }

      wolf_msgs::ImageOverlay overlay;
      overlay.id = tracked_id;
      overlay.pose = annotation.pose;
      overlay.label = object_label;
      overlay.image = ros_image;
      overlay_array.overlays.push_back(overlay);

      if (save_debug_crops && saved_ids.find(tracked_id) == saved_ids.end()) {
        const std::string file_path = debug_crops_dir + "/" + object_label + "_" + std::to_string(tracked_id) + ".png";
        try {
          cv::imwrite(file_path, cropped);
          ROS_INFO_STREAM("Saved cropped image to: " << file_path);
          saved_ids.insert(tracked_id);
        } catch (const cv::Exception& e) {
          ROS_WARN_STREAM("Failed to save cropped image: " << e.what());
        }
      }
    }
  }

  for (const auto& lost : tracker.getLostObjects(tracker_stamp, currently_detected)) {
    int id = -1;
    geometry_msgs::Pose pose;
    std::string label;
    std::tie(id, pose, label) = lost;
    if (publish_markers) {
      publishMarker(id, pose, label, false, map_frame);
    }
  }

  if (!map_annotations_out.annotations.empty()) {
    map_annotations_out.header.frame_id = map_frame;
    map_annotations_out.header.seq++;
    map_annotations_out.header.stamp = ros::Time::now();
    map_annotations_pub.publish(map_annotations_out);
    if (map_annotations_c2_pub) {
      map_annotations_c2_pub.publish(map_annotations_out);
    }
  }

  if (overlay_enabled && !overlay_array.overlays.empty()) {
    image_overlay_pub.publish(overlay_array);
    if (image_overlay_c2_pub) {
      image_overlay_c2_pub.publish(overlay_array);
    }
  }
}

void depthCb(const sensor_msgs::Image::ConstPtr& msg)
{
  last_depth = msg;
}

void cameraInfoCb(const sensor_msgs::CameraInfo::ConstPtr& msg)
{
  last_camera_info = msg;
}

void bbCb(const wolf_msgs::ObjectArray::ConstPtr& msg)
{
  last_bb = msg;
  if (!process_on_bbox || use_synchronizer) {
    return;
  }

  if (!last_image) {
    ROS_WARN_STREAM_THROTTLE(2.0, "Received bbox but no RGB image has been received yet.");
    return;
  }

  if (isAlreadyProcessed(msg)) {
    return;
  }

  if (!areRgbAndBbCloseEnough(msg->header.stamp, last_image->header.stamp)) {
    return;
  }

  processDetection(msg, last_image, getDepthForStamp(last_image->header.stamp), last_camera_info, *tf_buffer_ptr);
  markProcessed(msg);
}

void imageCb(const sensor_msgs::Image::ConstPtr& msg)
{
  last_image = msg;

  if (use_synchronizer) {
    return;
  }

  if (process_on_bbox) {
    if (last_bb && !isAlreadyProcessed(last_bb) &&
        areRgbAndBbCloseEnough(last_bb->header.stamp, last_image->header.stamp)) {
      processDetection(last_bb, last_image, getDepthForStamp(last_image->header.stamp), last_camera_info, *tf_buffer_ptr);
      markProcessed(last_bb);
    }
    return;
  }

  if (last_bb) {
    processDetection(last_bb, last_image, getDepthForStamp(last_image->header.stamp), last_camera_info, *tf_buffer_ptr);
    markProcessed(last_bb);
  }
}

void syncCb(const wolf_msgs::ObjectArray::ConstPtr& bb_msg, const sensor_msgs::Image::ConstPtr& image_msg)
{
  last_bb = bb_msg;
  last_image = image_msg;
  processDetection(bb_msg, image_msg, getDepthForStamp(image_msg->header.stamp), last_camera_info, *tf_buffer_ptr);
  markProcessed(bb_msg);
}
}  // namespace

int main(int argc, char* argv[])
{
  ros::init(argc, argv, "map_annotator_node");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  std::string robot_name_param;
  private_nh.param("robot_name", robot_name_param, std::string(""));
  private_nh.param("tf_prefix", tf_prefix, std::string(""));
  wolf_controller_utils::fixTFprefix(tf_prefix);
  private_nh.param("map_frame", map_frame, std::string("map"));
  private_nh.param("utm_frame", utm_frame, std::string("utm"));
  private_nh.param("depth_topic", depth_topic, std::string("camera/depth/image_raw"));
  private_nh.param("camera_info_topic", camera_info_topic, std::string("camera/camera_info"));
  private_nh.param("bb_topic", bb_topic, std::string("ai_utils_ros/objects"));
  private_nh.param("gps_topic", gps_topic, std::string("gps/fix"));
  private_nh.param("image_topic", image_topic, std::string("camera/image_raw"));
  private_nh.param("score_th", score_th, 0.8);
  private_nh.param("white_list", white_list, std::vector<std::string>());
  private_nh.param("publish_markers", publish_markers, true);
  private_nh.param("publish_image_overlays", publish_image_overlays, true);
  private_nh.param("process_on_bbox", process_on_bbox, false);
  private_nh.param("max_rgb_bb_age_s", max_rgb_bb_age_s, 0.0);
  private_nh.param("save_debug_crops", save_debug_crops, false);
  private_nh.param("debug_crops_dir", debug_crops_dir, std::string("/tmp"));
  private_nh.param("lost_object_timeout", lost_object_timeout, -1.0);
  private_nh.param("duplicate_radius", duplicate_radius, 3.0);
  private_nh.param("min_observations", min_observations, 1);
  private_nh.param("use_synchronizer", use_synchronizer, false);
  private_nh.param("depth_min_m", depth_min_m, 0.1);
  private_nh.param("depth_max_m", depth_max_m, 10.0);
  private_nh.param("max_depth_age_s", max_depth_age_s, 0.5);
  private_nh.param("enable_depthless_fallback", enable_depthless_fallback, true);
  private_nh.param("fallback_hfov_deg", fallback_hfov_deg, 87.0);
  private_nh.param("fallback_vfov_deg", fallback_vfov_deg, 58.0);
  private_nh.param("fallback_ground_z_m", fallback_ground_z_m, 0.0);
  private_nh.param("fallback_range_m", fallback_range_m, 5.0);
  private_nh.param("depth_min_valid_samples", depth_min_valid_samples, 12);
  private_nh.param("depth_bbox_inner_ratio", depth_bbox_inner_ratio, 0.6);
  private_nh.param("depth_outlier_sigma", depth_outlier_sigma, 2.5);
  private_nh.param("detection_merge_radius_m", detection_merge_radius_m, 0.75);
  private_nh.param("detection_merge_require_same_label", detection_merge_require_same_label, true);
  private_nh.param("tracker_max_update_jump_m", tracker_max_update_jump_m, 1.5);
  private_nh.param("tracker_smoothing_alpha", tracker_smoothing_alpha, 0.35);
  private_nh.param("tracker_prefer_label_association", tracker_prefer_label_association, true);
  private_nh.param("tracker_kf_measurement_noise_m", tracker_kf_measurement_noise_m, 0.6);
  private_nh.param("tracker_kf_process_noise_m", tracker_kf_process_noise_m, 1.5);
  private_nh.param("tracker_mahalanobis_gate", tracker_mahalanobis_gate, 14.16);
  private_nh.param("tracker_merge_radius_m", tracker_merge_radius_m, 0.75);
  private_nh.param("c2_robot_id", c2_robot_id, std::string(""));

  depth_min_valid_samples = std::max(1, depth_min_valid_samples);
  depth_bbox_inner_ratio = std::max(0.1, std::min(1.0, depth_bbox_inner_ratio));
  depth_outlier_sigma = std::max(0.5, depth_outlier_sigma);
  detection_merge_radius_m = std::max(0.0, detection_merge_radius_m);
  tracker_max_update_jump_m = std::max(0.0, tracker_max_update_jump_m);
  tracker_smoothing_alpha = std::max(0.0, std::min(1.0, tracker_smoothing_alpha));
  tracker_kf_measurement_noise_m = std::max(1e-3, tracker_kf_measurement_noise_m);
  tracker_kf_process_noise_m = std::max(1e-3, tracker_kf_process_noise_m);
  tracker_mahalanobis_gate = std::max(1.0, tracker_mahalanobis_gate);
  tracker_merge_radius_m = std::max(0.0, tracker_merge_radius_m);
  max_rgb_bb_age_s = std::max(0.0, max_rgb_bb_age_s);

  if (c2_robot_id.empty()) {
    c2_robot_id = robot_name_param;
  }
  c2_robot_id = normalizeRobotId(c2_robot_id);
  if (c2_robot_id.empty()) {
    c2_robot_id = "robot";
  }

  std::string legacy_rgbd_pc_topic;
  private_nh.param("rgbd_pc_topic", legacy_rgbd_pc_topic, std::string(""));
  if (!legacy_rgbd_pc_topic.empty()) {
    ROS_WARN_STREAM("Parameter ~rgbd_pc_topic is deprecated. Use ~depth_topic instead.");
    if (depth_topic == "camera/depth/image_raw") {
      depth_topic = legacy_rgbd_pc_topic;
    }
  }

  map_frame = tf_prefix + map_frame;
  utm_frame = tf_prefix + utm_frame;

  tracker = ObjectTracker(
    lost_object_timeout,
    duplicate_radius,
    min_observations,
    tracker_max_update_jump_m,
    tracker_smoothing_alpha,
    tracker_prefer_label_association,
    tracker_kf_measurement_noise_m,
    tracker_kf_process_noise_m,
    tracker_mahalanobis_gate,
    tracker_merge_radius_m);

  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener(tf_buffer);
  tf_buffer_ptr = &tf_buffer;

  map_annotations_pub = nh.advertise<wolf_msgs::MapAnnotations>("map_annotations", 10);
  const std::string map_annotations_topic = ros::names::resolve("map_annotations");
  const std::string image_overlay_topic = ros::names::resolve("image_overlays");
  ROS_INFO_STREAM("Map annotator C2 robot id: " << c2_robot_id);
  if (!c2_robot_id.empty()) {
    const std::string c2_map_annotations_topic = "/" + c2_robot_id + "/map_annotations";
    if (c2_map_annotations_topic != map_annotations_topic) {
      map_annotations_c2_pub = nh.advertise<wolf_msgs::MapAnnotations>(c2_map_annotations_topic, 10);
      ROS_INFO_STREAM("Publishing C2 alias for map annotations on " << c2_map_annotations_topic);
    }
  }
  if (publish_markers) {
    marker_pub = nh.advertise<visualization_msgs::Marker>("object_markers", 10);
  }
  if (publish_image_overlays) {
    image_overlay_pub = nh.advertise<wolf_msgs::ImageOverlayArray>("image_overlays", 10);
    if (!c2_robot_id.empty()) {
      const std::string c2_image_overlay_topic = "/" + c2_robot_id + "/image_overlays";
      if (c2_image_overlay_topic != image_overlay_topic) {
        image_overlay_c2_pub = nh.advertise<wolf_msgs::ImageOverlayArray>(c2_image_overlay_topic, 10);
        ROS_INFO_STREAM("Publishing C2 alias for image overlays on " << c2_image_overlay_topic);
      }
    }
  }

  gps_map_converter = std::make_shared<wolf_navigation_utils::GpsMapConverter>(nh);
  gps_map_converter->init(tf_prefix, gps_topic, map_frame, utm_frame);

  ros::Subscriber depth_sub = nh.subscribe(depth_topic, 10, depthCb);
  ros::Subscriber camera_info_sub = nh.subscribe(camera_info_topic, 10, cameraInfoCb);

  if (use_synchronizer) {
    ROS_INFO("map_annotator running in SYNCHRONIZED mode (bbox + image), with cached depth/camera_info.");

    message_filters::Subscriber<wolf_msgs::ObjectArray> bb_sub(nh, bb_topic, 100);
    message_filters::Subscriber<sensor_msgs::Image> rgb_sub(nh, image_topic, 100);

    using SyncPolicy = message_filters::sync_policies::ApproximateTime<wolf_msgs::ObjectArray, sensor_msgs::Image>;
    message_filters::Synchronizer<SyncPolicy> sync(SyncPolicy(20), bb_sub, rgb_sub);
    sync.registerCallback(boost::bind(&syncCb, _1, _2));

    ros::spin();
  } else {
    ROS_INFO_STREAM("map_annotator running in NON-SYNCHRONIZED mode. "
                    << "Trigger=" << (process_on_bbox ? "bbox-driven" : "image-driven")
                    << ", max_rgb_bb_age_s=" << max_rgb_bb_age_s
                    << ", save_debug_crops=" << (save_debug_crops ? "true" : "false"));
    ros::Subscriber bb_sub = nh.subscribe(bb_topic, 10, bbCb);
    ros::Subscriber image_sub = nh.subscribe(image_topic, 10, imageCb);
    ros::spin();
  }

  return 0;
}
