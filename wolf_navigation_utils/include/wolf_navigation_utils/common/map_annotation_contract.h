#ifndef WOLF_NAVIGATION_UTILS_MAP_ANNOTATION_CONTRACT_H
#define WOLF_NAVIGATION_UTILS_MAP_ANNOTATION_CONTRACT_H

// The WOLF producer coordinate contract (R03).
//
// The *core* of this contract -- how a raw detection pixel becomes a
// camera-optical coordinate, how such a coordinate is resolved into another
// frame, and the rule that a coordinate's declared frame must match the frame
// it was actually resolved into -- is expressed on plain, ROS-free types. This
// is deliberate: the producer's coordinate semantics can then be proven with
// any C++ toolchain (a known-geometry proof of R03-AC1) even on a runner that
// has no ROS1 installation. The ROS message-typed functions used by the live
// node are thin adapters over this core, so there is a single source of truth
// for the geometry and the frame rule.
//
// Define WOLF_MAP_ANNOTATION_CONTRACT_CORE_ONLY before including this header to
// compile just the ROS-free core (used by the standalone contract proof).

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>

#ifndef WOLF_MAP_ANNOTATION_CONTRACT_CORE_ONLY
#include <ros/time.h>
#include <std_msgs/Header.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#endif

namespace wolf_navigation_utils
{

// ---------------------------------------------------------------------------
// ROS-free core: single source of truth for the coordinate contract.
// ---------------------------------------------------------------------------

// Documented position tolerance (meters) for the end-to-end coordinate
// contract (R03-AC2). After the producer resolves a detection from camera
// optical coordinates into the robot map frame, and C2 canonicalizes that same
// observation into the C2 map frame, the resulting canonical position must
// agree with the closed-form geometry to within this bound. Both legs are exact
// rigid-body transforms (the same quaternion doTransform convention used by the
// live producer TF lookup and by the C2 normalizer), so the realized error is
// orders of magnitude smaller than this budget; the known-geometry proofs assert
// the composed position lands inside it.
constexpr double kMapAnnotationPositionToleranceM = 1e-3;

// Pinhole intrinsics together with the optical frame they were calibrated in.
// The optical frame is the truthful source frame of any pixel back-projection:
// the resulting coordinates are camera-relative, NOT map-relative.
struct PinholeCameraModel
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  std::string optical_frame;
};

// A 3D point that carries the source frame its numbers are stated in. Keeping
// the frame next to the coordinates is what lets the contract check that the
// two stay mutually truthful.
struct FramedPoint
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  std::string frame_id;
};

// A rigid source->target transform (quaternion + translation) that names both
// frames, mirroring a /tf TransformStamped: target_frame == header.frame_id
// (parent), source_frame == child_frame_id.
struct FramedTransform
{
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  std::string target_frame;
  std::string source_frame;
};

// Back-project a pixel measurement at metric depth into CAMERA OPTICAL
// coordinates. The returned point declares the optical frame as its source
// frame so downstream code cannot mistake these camera-relative numbers for
// map-relative ones. This is the producer's single definition of what a raw
// detection coordinate means before localization.
inline FramedPoint backprojectPixelToCameraOpticalCore(
  const PinholeCameraModel& camera,
  const double u,
  const double v,
  const double depth_m)
{
  FramedPoint point;
  point.frame_id = camera.optical_frame;
  point.x = (u - camera.cx) * depth_m / camera.fx;
  point.y = (v - camera.cy) * depth_m / camera.fy;
  point.z = depth_m;
  return point;
}

// Apply a rigid source->target transform to a point stated in the source frame.
// The result carries the target frame, so its declared frame and its numeric
// semantics stay mutually truthful. Mirrors the tf2 doTransform convention used
// by the producer's live TF lookup.
inline FramedPoint transformPointToFrameCore(
  const FramedPoint& source_point,
  const FramedTransform& source_to_target)
{
  const double vx = source_point.x;
  const double vy = source_point.y;
  const double vz = source_point.z;

  // v' = v + 2 * q_vec x (q_vec x v + w * v)
  const double tx = 2.0 * (source_to_target.qy * vz - source_to_target.qz * vy);
  const double ty = 2.0 * (source_to_target.qz * vx - source_to_target.qx * vz);
  const double tz = 2.0 * (source_to_target.qx * vy - source_to_target.qy * vx);

  FramedPoint out;
  out.frame_id = source_to_target.target_frame;
  out.x = vx + source_to_target.qw * tx +
          (source_to_target.qy * tz - source_to_target.qz * ty) + source_to_target.tx;
  out.y = vy + source_to_target.qw * ty +
          (source_to_target.qz * tx - source_to_target.qx * tz) + source_to_target.ty;
  out.z = vz + source_to_target.qw * tz +
          (source_to_target.qx * ty - source_to_target.qy * tx) + source_to_target.tz;
  return out;
}

// A localized annotation is only truthful when the frame the coordinates were
// actually resolved into equals the frame the annotation declares. A pose that
// still carries the optical (or any non-map) frame after localization means the
// numbers and the declared frame disagree and must be rejected/diagnosed rather
// than published as if they were map-relative.
inline bool validateMapAnnotationFrame(
  const std::string& declared_frame,
  const std::string& resolved_frame,
  std::string* reason)
{
  const auto fail = [reason](const std::string& message) {
      if (reason) {
        *reason = message;
      }
      return false;
    };

  if (declared_frame.empty()) {
    return fail("map annotation declares no frame");
  }
  if (resolved_frame.empty()) {
    return fail("localized coordinates carry no source frame");
  }
  if (resolved_frame != declared_frame) {
    return fail(
      "localized coordinate frame '" + resolved_frame +
      "' does not match declared annotation frame '" + declared_frame + "'");
  }

  if (reason) {
    reason->clear();
  }
  return true;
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

// ---------------------------------------------------------------------------
// ROS adapters: thin wrappers over the ROS-free core, used by the live node.
// ---------------------------------------------------------------------------
#ifndef WOLF_MAP_ANNOTATION_CONTRACT_CORE_ONLY

// Back-project into a PointStamped whose header truthfully carries the optical
// source frame and the RGB measurement stamp.
inline geometry_msgs::PointStamped backprojectPixelToCameraOptical(
  const PinholeCameraModel& camera,
  const double u,
  const double v,
  const double depth_m,
  const ros::Time& measurement_stamp)
{
  const FramedPoint core = backprojectPixelToCameraOpticalCore(camera, u, v, depth_m);
  geometry_msgs::PointStamped point;
  point.header.frame_id = core.frame_id;
  point.header.stamp = measurement_stamp;
  point.point.x = core.x;
  point.point.y = core.y;
  point.point.z = core.z;
  return point;
}

// Apply a /tf TransformStamped (header.frame_id = target/parent,
// child_frame_id = source) to a point stated in the source frame, keeping the
// measurement stamp and stamping the result with the target frame.
inline geometry_msgs::PointStamped transformPointToFrame(
  const geometry_msgs::PointStamped& source_point,
  const geometry_msgs::TransformStamped& source_to_target)
{
  FramedPoint core_source;
  core_source.x = source_point.point.x;
  core_source.y = source_point.point.y;
  core_source.z = source_point.point.z;
  core_source.frame_id = source_point.header.frame_id;

  FramedTransform core_transform;
  core_transform.qx = source_to_target.transform.rotation.x;
  core_transform.qy = source_to_target.transform.rotation.y;
  core_transform.qz = source_to_target.transform.rotation.z;
  core_transform.qw = source_to_target.transform.rotation.w;
  core_transform.tx = source_to_target.transform.translation.x;
  core_transform.ty = source_to_target.transform.translation.y;
  core_transform.tz = source_to_target.transform.translation.z;
  core_transform.target_frame = source_to_target.header.frame_id;
  core_transform.source_frame = source_to_target.child_frame_id;

  const FramedPoint core_out = transformPointToFrameCore(core_source, core_transform);

  geometry_msgs::PointStamped out;
  out.header.frame_id = core_out.frame_id;
  out.header.stamp = source_point.header.stamp;
  out.point.x = core_out.x;
  out.point.y = core_out.y;
  out.point.z = core_out.z;
  return out;
}

// Validate the source metadata used to back-project an RGB detection. Pixel
// projection is only meaningful when RGB, calibration and registered depth all
// describe the same optical frame. The RGB stamp is the measurement time and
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

#endif  // WOLF_MAP_ANNOTATION_CONTRACT_CORE_ONLY

}  // namespace wolf_navigation_utils

#endif  // WOLF_NAVIGATION_UTILS_MAP_ANNOTATION_CONTRACT_H
