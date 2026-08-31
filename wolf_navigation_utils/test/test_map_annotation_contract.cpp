#include <gtest/gtest.h>

#include <wolf_navigation_utils/common/map_annotation_contract.h>

namespace
{

std_msgs::Header header(double stamp, const std::string& frame)
{
  std_msgs::Header value;
  value.stamp = ros::Time(stamp);
  value.frame_id = frame;
  return value;
}

TEST(MapAnnotationContract, PreservesRgbMeasurementTimeInMapObservation)
{
  const auto output = wolf_navigation_utils::makeMapAnnotationHeader(
    "ugv_1/map", ros::Time(42.125), 17U);
  EXPECT_EQ(output.frame_id, "ugv_1/map");
  EXPECT_EQ(output.stamp, ros::Time(42.125));
  EXPECT_EQ(output.seq, 17U);
}

TEST(MapAnnotationContract, AcceptsRegisteredInputsInOneOpticalFrame)
{
  const auto image = header(10.0, "ugv_1/camera_optical_frame");
  const auto depth = header(10.04, "ugv_1/camera_optical_frame");
  std::string reason;
  EXPECT_TRUE(wolf_navigation_utils::validateMapAnnotationSource(
    image, "ugv_1/camera_optical_frame", &depth, 0.1, &reason));
  EXPECT_TRUE(reason.empty());
}

TEST(MapAnnotationContract, RejectsFrameRelabelingAndStaleDepth)
{
  const auto image = header(10.0, "ugv_1/camera_optical_frame");
  auto depth = header(10.0, "ugv_1/camera_link");
  std::string reason;
  EXPECT_FALSE(wolf_navigation_utils::validateMapAnnotationSource(
    image, "ugv_1/camera_optical_frame", &depth, 0.1, &reason));
  EXPECT_NE(reason.find("does not match RGB frame"), std::string::npos);

  depth = header(10.2, "ugv_1/camera_optical_frame");
  EXPECT_FALSE(wolf_navigation_utils::validateMapAnnotationSource(
    image, "ugv_1/camera_optical_frame", &depth, 0.1, &reason));
  EXPECT_NE(reason.find("age bound"), std::string::npos);
}

TEST(MapAnnotationContract, RejectsMissingMeasurementMetadata)
{
  std::string reason;
  EXPECT_FALSE(wolf_navigation_utils::validateMapAnnotationSource(
    header(0.0, "ugv_1/camera_optical_frame"),
    "ugv_1/camera_optical_frame", nullptr, 0.1, &reason));
  EXPECT_NE(reason.find("timestamp"), std::string::npos);

  EXPECT_FALSE(wolf_navigation_utils::validateMapAnnotationSource(
    header(10.0, ""), "", nullptr, 0.1, &reason));
  EXPECT_NE(reason.find("source frame"), std::string::npos);
}

TEST(MapAnnotationContract, PublishesTruthfulEmptyCycleAsLiveObservation)
{
  EXPECT_TRUE(wolf_navigation_utils::shouldPublishMapAnnotationCycle(0U, false));

  const auto output = wolf_navigation_utils::makeMapAnnotationHeader(
    "ugv_1/map", ros::Time(84.5), 18U);
  EXPECT_EQ(output.frame_id, "ugv_1/map");
  EXPECT_EQ(output.stamp, ros::Time(84.5));
  EXPECT_EQ(output.seq, 18U);
}

TEST(MapAnnotationContract, DoesNotReportEmptyLivenessAfterLocalizationFailure)
{
  EXPECT_FALSE(wolf_navigation_utils::shouldPublishMapAnnotationCycle(0U, true));
  EXPECT_TRUE(wolf_navigation_utils::shouldPublishMapAnnotationCycle(1U, true));
}

TEST(MapAnnotationContract, BackprojectsPixelIntoCameraOpticalFrame)
{
  wolf_navigation_utils::PinholeCameraModel camera;
  camera.fx = 500.0;
  camera.fy = 500.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  camera.optical_frame = "ugv_1/camera_optical_frame";

  // A detection 100 px right and 60 px below the principal point at 4 m depth.
  const auto point = wolf_navigation_utils::backprojectPixelToCameraOptical(
    camera, 420.0, 300.0, 4.0, ros::Time(7.5));

  // Coordinates are camera-relative and truthfully declare the optical frame.
  EXPECT_EQ(point.header.frame_id, "ugv_1/camera_optical_frame");
  EXPECT_EQ(point.header.stamp, ros::Time(7.5));
  EXPECT_NEAR(point.point.x, (420.0 - 320.0) * 4.0 / 500.0, 1e-9);  // 0.8 m
  EXPECT_NEAR(point.point.y, (300.0 - 240.0) * 4.0 / 500.0, 1e-9);  // 0.48 m
  EXPECT_NEAR(point.point.z, 4.0, 1e-9);
}

// Known-geometry proof (R03-AC1): a detection at a known pixel/depth, viewed by
// a camera at a known map pose, must produce a map annotation whose numeric
// position AND whose declared frame are mutually truthful at the producer
// boundary.
TEST(MapAnnotationContract, ProducerBoundaryPositionAndHeaderAreMutuallyTruthful)
{
  wolf_navigation_utils::PinholeCameraModel camera;
  camera.fx = 500.0;
  camera.fy = 500.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  camera.optical_frame = "ugv_1/camera_optical_frame";

  // Detection on the principal axis at 5 m: camera-optical point is (0, 0, 5).
  const ros::Time measured(12.25);
  const auto camera_point =
    wolf_navigation_utils::backprojectPixelToCameraOptical(camera, 320.0, 240.0, 5.0, measured);
  ASSERT_NEAR(camera_point.point.x, 0.0, 1e-9);
  ASSERT_NEAR(camera_point.point.y, 0.0, 1e-9);
  ASSERT_NEAR(camera_point.point.z, 5.0, 1e-9);

  // Camera optical frame in map: -90 deg roll about map X, translated to
  // (2,1,0). Under this rotation the optical +Z (forward) maps to map +Y, so a
  // point 5 m ahead of the camera must land 5 m along map +Y from the camera
  // origin.
  geometry_msgs::TransformStamped optical_to_map;
  optical_to_map.header.frame_id = "ugv_1/map";       // target / parent
  optical_to_map.child_frame_id = "ugv_1/camera_optical_frame";  // source
  optical_to_map.header.stamp = measured;
  optical_to_map.transform.translation.x = 2.0;
  optical_to_map.transform.translation.y = 1.0;
  optical_to_map.transform.translation.z = 0.0;
  optical_to_map.transform.rotation.x = -std::sqrt(0.5);  // sin(-45 deg)
  optical_to_map.transform.rotation.y = 0.0;
  optical_to_map.transform.rotation.z = 0.0;
  optical_to_map.transform.rotation.w = std::sqrt(0.5);   // cos(-45 deg)

  const auto map_point =
    wolf_navigation_utils::transformPointToFrame(camera_point, optical_to_map);

  // Header is truthful: coordinates now declare the map frame, RGB stamp kept.
  EXPECT_EQ(map_point.header.frame_id, "ugv_1/map");
  EXPECT_EQ(map_point.header.stamp, measured);

  // Position is truthful: closed-form expected map coordinates.
  EXPECT_NEAR(map_point.point.x, 2.0, 1e-9);
  EXPECT_NEAR(map_point.point.y, 1.0 + 5.0, 1e-9);
  EXPECT_NEAR(map_point.point.z, 0.0, 1e-9);

  // The published annotation header is built from the resolved frame and the
  // measurement stamp, and the frame guard confirms the two agree.
  const auto header =
    wolf_navigation_utils::makeMapAnnotationHeader("ugv_1/map", measured, 3U);
  std::string reason;
  EXPECT_TRUE(wolf_navigation_utils::validateMapAnnotationFrame(
    header.frame_id, map_point.header.frame_id, &reason));
  EXPECT_TRUE(reason.empty());
}

// End-to-end proof (R03-AC2): the SAME detection, once resolved by the producer
// into the robot map frame and then canonicalized by C2 into the C2 map frame,
// reaches its canonical map position within the documented tolerance. The
// producer leg and the C2 canonicalization leg are both exact rigid transforms
// in the identical quaternion doTransform convention (transformPointToFrame is
// the single source of truth the live producer TF lookup and the C2 normalizer
// both realize), so composing them here proves the full producer->/c2/detections
// chain is geometrically truthful without relabeling optical coordinates.
TEST(MapAnnotationContract, ProducerToC2CanonicalMapPositionWithinDocumentedTolerance)
{
  wolf_navigation_utils::PinholeCameraModel camera;
  camera.fx = 500.0;
  camera.fy = 500.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  camera.optical_frame = "ugv_1/camera_optical_frame";

  // Producer leg: a detection on the principal axis at 5 m back-projects to the
  // camera-optical point (0,0,5), truthfully declaring the optical frame.
  const ros::Time measured(31.5);
  const auto camera_point =
    wolf_navigation_utils::backprojectPixelToCameraOptical(camera, 320.0, 240.0, 5.0, measured);
  ASSERT_EQ(camera_point.header.frame_id, "ugv_1/camera_optical_frame");

  // Producer leg: optical -> ugv_1/map (-90 deg roll about map X, +Y forward,
  // translated to (2,1,0)) resolves the point to (2, 6, 0) in ugv_1/map.
  geometry_msgs::TransformStamped optical_to_ugv_map;
  optical_to_ugv_map.header.frame_id = "ugv_1/map";
  optical_to_ugv_map.child_frame_id = "ugv_1/camera_optical_frame";
  optical_to_ugv_map.header.stamp = measured;
  optical_to_ugv_map.transform.translation.x = 2.0;
  optical_to_ugv_map.transform.translation.y = 1.0;
  optical_to_ugv_map.transform.rotation.x = -std::sqrt(0.5);
  optical_to_ugv_map.transform.rotation.w = std::sqrt(0.5);
  const auto ugv_map_point =
    wolf_navigation_utils::transformPointToFrame(camera_point, optical_to_ugv_map);
  ASSERT_EQ(ugv_map_point.header.frame_id, "ugv_1/map");
  ASSERT_NEAR(ugv_map_point.point.x, 2.0, 1e-9);
  ASSERT_NEAR(ugv_map_point.point.y, 6.0, 1e-9);

  // C2 canonicalization leg: ugv_1/map -> c2_map (+90 deg yaw about Z, translated
  // to (10,0,0)) at the SAME measurement stamp. (2,6) -> (-6,2) -> +(10,0) = (4,2).
  geometry_msgs::TransformStamped ugv_map_to_c2_map;
  ugv_map_to_c2_map.header.frame_id = "c2_map";
  ugv_map_to_c2_map.child_frame_id = "ugv_1/map";
  ugv_map_to_c2_map.header.stamp = measured;
  ugv_map_to_c2_map.transform.translation.x = 10.0;
  ugv_map_to_c2_map.transform.rotation.z = std::sqrt(0.5);
  ugv_map_to_c2_map.transform.rotation.w = std::sqrt(0.5);
  const auto c2_map_point =
    wolf_navigation_utils::transformPointToFrame(ugv_map_point, ugv_map_to_c2_map);

  // The observation reaches the canonical C2 map frame, keeps its measurement
  // stamp, and lands within the documented position tolerance (R03-AC2).
  EXPECT_EQ(c2_map_point.header.frame_id, "c2_map");
  EXPECT_EQ(c2_map_point.header.stamp, measured);
  EXPECT_LE(std::fabs(c2_map_point.point.x - 4.0),
            wolf_navigation_utils::kMapAnnotationPositionToleranceM);
  EXPECT_LE(std::fabs(c2_map_point.point.y - 2.0),
            wolf_navigation_utils::kMapAnnotationPositionToleranceM);
  EXPECT_LE(std::fabs(c2_map_point.point.z - 0.0),
            wolf_navigation_utils::kMapAnnotationPositionToleranceM);

  // The canonical position is never accepted while still labeled with a
  // non-canonical (optical) source frame, so optical coordinates cannot be
  // silently relabeled as C2 map coordinates.
  std::string reason;
  EXPECT_FALSE(wolf_navigation_utils::validateMapAnnotationFrame(
    "c2_map", "ugv_1/camera_optical_frame", &reason));
}

TEST(MapAnnotationContract, RejectsCoordinatesLeftInOpticalFrame)
{
  std::string reason;
  // Numbers were never resolved to map: declared map frame vs optical frame.
  EXPECT_FALSE(wolf_navigation_utils::validateMapAnnotationFrame(
    "ugv_1/map", "ugv_1/camera_optical_frame", &reason));
  EXPECT_NE(reason.find("does not match declared annotation frame"), std::string::npos);

  EXPECT_TRUE(wolf_navigation_utils::validateMapAnnotationFrame(
    "ugv_1/map", "ugv_1/map", &reason));
  EXPECT_TRUE(reason.empty());

  EXPECT_FALSE(wolf_navigation_utils::validateMapAnnotationFrame("ugv_1/map", "", &reason));
  EXPECT_NE(reason.find("no source frame"), std::string::npos);
}

}  // namespace

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
