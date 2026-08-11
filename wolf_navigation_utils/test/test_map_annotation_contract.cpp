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

}  // namespace

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
