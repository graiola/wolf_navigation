#ifndef WOLF_NAVIGATION_UTILS_MAP_ANNOTATION_CONTRACT_H
#define WOLF_NAVIGATION_UTILS_MAP_ANNOTATION_CONTRACT_H

#include <ros/time.h>
#include <std_msgs/Header.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>

namespace wolf_navigation_utils
{

// Validate the source metadata used to back-project an RGB detection.  Pixel
// projection is only meaningful when RGB, calibration and registered depth all
// describe the same optical frame.  The RGB stamp is the measurement time and
// must remain authoritative through map localization and publication.
inline bool validateMapAnnotationSource(
  const std_msgs::Header& image_header,
  const std::string& intrinsics_frame,
  const std_msgs::Header* depth_header,
  const double max_depth_age_s,
  std::string* reason)
{
  const auto fail = [reason](const std::string& message) {
      if (reason) {
        *reason = message;
      }
      return false;
    };

  if (image_header.stamp.isZero()) {
    return fail("RGB image has no measurement timestamp");
  }
  if (image_header.frame_id.empty()) {
    return fail("RGB image has no source frame");
  }
  if (intrinsics_frame.empty()) {
    return fail("camera intrinsics have no source frame");
  }
  if (intrinsics_frame != image_header.frame_id) {
    return fail(
      "camera intrinsics frame '" + intrinsics_frame +
      "' does not match RGB frame '" + image_header.frame_id + "'");
  }

  if (depth_header) {
    if (depth_header->stamp.isZero()) {
      return fail("depth image has no measurement timestamp");
    }
    if (depth_header->frame_id != image_header.frame_id) {
      return fail(
        "depth frame '" + depth_header->frame_id +
        "' does not match RGB frame '" + image_header.frame_id + "'");
    }
    if (max_depth_age_s > 0.0 &&
        std::fabs((image_header.stamp - depth_header->stamp).toSec()) > max_depth_age_s) {
      return fail("depth and RGB measurement timestamps exceed the configured age bound");
    }
  }

  if (reason) {
    reason->clear();
  }
  return true;
}

inline std_msgs::Header makeMapAnnotationHeader(
  const std::string& map_frame,
  const ros::Time& measurement_stamp,
  const uint32_t sequence)
{
  std_msgs::Header header;
  header.frame_id = map_frame;
  header.stamp = measurement_stamp;
  header.seq = sequence;
  return header;
}

// A successfully validated observation with no accepted detections is a live
// negative observation and must be published as an empty array. Conversely,
// an empty result caused by failed localization cannot truthfully mean that no
// target was observed, so it must not be used as a liveness heartbeat.
inline bool shouldPublishMapAnnotationCycle(
  const std::size_t annotation_count,
  const bool localization_failed)
{
  return annotation_count > 0U || !localization_failed;
}

}  // namespace wolf_navigation_utils

#endif  // WOLF_NAVIGATION_UTILS_MAP_ANNOTATION_CONTRACT_H
