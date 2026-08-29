#include <gtest/gtest.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <competition_slam/livox_message_bridge.h>

namespace competition_slam {
namespace {

unitree_guide::CustomPoint makePoint(const float x, const uint32_t offset_time,
                                     const uint8_t reflectivity,
                                     const uint8_t tag, const uint8_t line) {
  unitree_guide::CustomPoint point;
  point.x = x;
  point.y = 0.0F;
  point.z = 0.0F;
  point.offset_time = offset_time;
  point.reflectivity = reflectivity;
  point.tag = tag;
  point.line = line;
  return point;
}

TEST(LivoxMessageBridgeTest, RejectsOnlyPointsStrictlyInsideBlindRadius) {
  unitree_guide::CustomMsg input;
  input.points.push_back(makePoint(0.05F, 10U, 1U, 2U, 3U));
  input.points.push_back(makePoint(0.10F, 20U, 4U, 5U, 6U));
  input.points.push_back(makePoint(1.00F, 30U, 7U, 8U, 9U));
  input.point_num = input.points.size();

  const auto output = LivoxMessageBridge::filterAndConvert(input, 0.1F, 30.0F);

  ASSERT_EQ(2U, output.points.size());
  EXPECT_FLOAT_EQ(0.10F, output.points[0].x);
  EXPECT_FLOAT_EQ(1.00F, output.points[1].x);
  EXPECT_EQ(2U, output.point_num);
}

TEST(LivoxMessageBridgeTest, PreservesScanAndRetainedPointMetadata) {
  unitree_guide::CustomMsg input;
  input.header.seq = 42U;
  input.header.stamp = ros::Time(12U, 345U);
  input.header.frame_id = "laser_livox";
  input.timebase = 123456789ULL;
  input.lidar_id = 11U;
  input.rsvd[0] = 12U;
  input.rsvd[1] = 13U;
  input.rsvd[2] = 14U;
  input.points.push_back(makePoint(0.10F, 20U, 4U, 5U, 6U));
  input.points.push_back(makePoint(1.00F, 30U, 7U, 8U, 9U));
  input.point_num = input.points.size();

  const auto output = LivoxMessageBridge::filterAndConvert(input, 0.1F, 30.0F);

  EXPECT_EQ(input.header, output.header);
  EXPECT_EQ(input.timebase, output.timebase);
  EXPECT_EQ(input.lidar_id, output.lidar_id);
  EXPECT_EQ(input.rsvd, output.rsvd);
  ASSERT_EQ(2U, output.points.size());
  EXPECT_EQ(20U, output.points[0].offset_time);
  EXPECT_EQ(4U, output.points[0].reflectivity);
  EXPECT_EQ(5U, output.points[0].tag);
  EXPECT_EQ(6U, output.points[0].line);
  EXPECT_EQ(30U, output.points[1].offset_time);
  EXPECT_FLOAT_EQ(1.00F, output.points[1].x);
}

TEST(LivoxMessageBridgeTest, RejectsPointsBeyondConfiguredMaximumRange) {
  unitree_guide::CustomMsg input;
  input.points.push_back(makePoint(29.9F, 0U, 0U, 0U, 0U));
  input.points.push_back(makePoint(30.0F, 0U, 0U, 0U, 0U));
  input.points.push_back(makePoint(30.1F, 0U, 0U, 0U, 0U));
  input.point_num = input.points.size();

  const auto output = LivoxMessageBridge::filterAndConvert(input, 0.1F, 30.0F);

  ASSERT_EQ(2U, output.points.size());
  EXPECT_FLOAT_EQ(29.9F, output.points[0].x);
  EXPECT_FLOAT_EQ(30.0F, output.points[1].x);
  EXPECT_EQ(2U, output.point_num);
}

TEST(LivoxMessageBridgeTest, BuildsInstantaneousPointCloud2ForSimulation) {
  unitree_guide::CustomMsg input;
  input.header.seq = 9U;
  input.header.stamp = ros::Time(12U, 34U);
  input.header.frame_id = "laser_livox";
  input.points.push_back(makePoint(1.0F, 0U, 7U, 0U, 0U));
  input.points.push_back(makePoint(2.0F, 0U, 8U, 0U, 0U));

  const auto filtered =
      LivoxMessageBridge::filterAndConvert(input, 0.1F, 30.0F);
  const auto output = LivoxMessageBridge::toPointCloud2(filtered);

  EXPECT_EQ(input.header, output.header);
  EXPECT_EQ(2U, output.width);
  sensor_msgs::PointCloud2ConstIterator<float> x(output, "x");
  sensor_msgs::PointCloud2ConstIterator<float> intensity(output, "intensity");
  EXPECT_FLOAT_EQ(1.0F, *x);
  EXPECT_FLOAT_EQ(7.0F, *intensity);
  ++x;
  ++intensity;
  EXPECT_FLOAT_EQ(2.0F, *x);
  EXPECT_FLOAT_EQ(8.0F, *intensity);
}

TEST(LivoxMessageBridgeTest, CombinesFramesUsingFirstStampAndPerFrameOffsets) {
  livox_ros_driver::CustomMsg first;
  first.header.stamp = ros::Time(10U, 0U);
  livox_ros_driver::CustomPoint first_point;
  first_point.x = 1.0F;
  first_point.offset_time = 1000U;
  first.points.push_back(first_point);

  livox_ros_driver::CustomMsg second;
  second.header.stamp = ros::Time(10U, 100000000U);
  second.header.frame_id = "laser_livox";
  livox_ros_driver::CustomPoint second_point;
  second_point.x = 2.0F;
  second_point.offset_time = 2000U;
  second.points.push_back(second_point);

  const auto output = LivoxMessageBridge::combineFrames({first, second});

  EXPECT_EQ(first.header.stamp, output.header.stamp);
  EXPECT_EQ(second.header.frame_id, output.header.frame_id);
  EXPECT_EQ(first.header.stamp.toNSec(), output.timebase);
  ASSERT_EQ(2U, output.points.size());
  EXPECT_FLOAT_EQ(1.0F, output.points[0].x);
  EXPECT_EQ(1000U, output.points[0].offset_time);
  EXPECT_FLOAT_EQ(2.0F, output.points[1].x);
  EXPECT_EQ(100002000U, output.points[1].offset_time);
  EXPECT_EQ(2U, output.point_num);
}

TEST(LivoxMessageBridgeTest, ThreeFrameWindowSpansTwoTenthsOfASecond) {
  std::vector<livox_ros_driver::CustomMsg> frames(3);
  frames[0].header.stamp = ros::Time(10U, 0U);
  frames[1].header.stamp = ros::Time(10U, 100000000U);
  frames[2].header.stamp = ros::Time(10U, 200000000U);
  for (std::size_t index = 0; index < frames.size(); ++index) {
    livox_ros_driver::CustomPoint point;
    point.x = static_cast<float>(index + 1U);
    point.offset_time = 0U;
    frames[index].points.push_back(point);
  }

  const auto output = LivoxMessageBridge::combineFrames(frames);

  EXPECT_EQ(frames.front().header.stamp, output.header.stamp);
  ASSERT_EQ(3U, output.points.size());
  EXPECT_EQ(0U, output.points[0].offset_time);
  EXPECT_EQ(100000000U, output.points[1].offset_time);
  EXPECT_EQ(200000000U, output.points[2].offset_time);
}

TEST(LivoxMessageBridgeTest, EmitsOnlyCompleteNonOverlappingWindows) {
  std::vector<livox_ros_driver::CustomMsg> pending_frames;
  livox_ros_driver::CustomMsg completed_window;

  for (uint32_t index = 0U; index < 4U; ++index) {
    livox_ros_driver::CustomMsg frame;
    frame.header.stamp = ros::Time(10U, index * 100000000U);
    livox_ros_driver::CustomPoint point;
    point.x = static_cast<float>(index);
    frame.points.push_back(point);
    EXPECT_FALSE(LivoxMessageBridge::accumulateCompleteWindow(
        frame, 5U, &pending_frames, &completed_window));
  }

  livox_ros_driver::CustomMsg fifth;
  fifth.header.stamp = ros::Time(10U, 400000000U);
  livox_ros_driver::CustomPoint fifth_point;
  fifth_point.x = 4.0F;
  fifth.points.push_back(fifth_point);
  EXPECT_TRUE(LivoxMessageBridge::accumulateCompleteWindow(
      fifth, 5U, &pending_frames, &completed_window));
  EXPECT_TRUE(pending_frames.empty());
  ASSERT_EQ(5U, completed_window.points.size());

  livox_ros_driver::CustomMsg sixth;
  sixth.header.stamp = ros::Time(10U, 500000000U);
  EXPECT_FALSE(LivoxMessageBridge::accumulateCompleteWindow(
      sixth, 5U, &pending_frames, &completed_window));
  EXPECT_EQ(1U, pending_frames.size());
}

TEST(LivoxMessageBridgeTest, DropsPendingWindowWhenSimulationTimeMovesBack) {
  std::vector<livox_ros_driver::CustomMsg> pending_frames;
  livox_ros_driver::CustomMsg completed_window;
  livox_ros_driver::CustomMsg late_frame;
  late_frame.header.stamp = ros::Time(20U, 0U);
  EXPECT_FALSE(LivoxMessageBridge::accumulateCompleteWindow(
      late_frame, 2U, &pending_frames, &completed_window));

  livox_ros_driver::CustomMsg reset_frame;
  reset_frame.header.stamp = ros::Time(1U, 0U);
  EXPECT_FALSE(LivoxMessageBridge::accumulateCompleteWindow(
      reset_frame, 2U, &pending_frames, &completed_window));
  ASSERT_EQ(1U, pending_frames.size());
  EXPECT_EQ(reset_frame.header.stamp, pending_frames.front().header.stamp);
}

}  // namespace
}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
