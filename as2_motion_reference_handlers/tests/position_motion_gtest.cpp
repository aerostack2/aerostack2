// Copyright 2026 Universidad Politécnica de Madrid
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Universidad Politécnica de Madrid nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


/*!*******************************************************************************************
 *  \file       position_motion_gtest.cpp
 *  \brief      Tests for the POSITION motion reference handler.
 *  \authors    Pedro Arias Pérez
 ********************************************************************************/

#include "as2_motion_reference_handlers/position_motion.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "gtest/gtest.h"
#include "mocks/destinations_mock.hpp"

namespace as2
{
namespace motion_reference_handlers_test
{

using as2_msgs::msg::ControlMode;
using motionReferenceHandlers::PositionMotion;

namespace
{

bool poseAndTwistReceived(DestinationsMock & destinations, const int count)
{
  return waitFor(
    [&destinations, count]() {
      return destinations.reference_pose_commands_ >= count &&
      destinations.reference_twist_commands_ >= count;
    });
}

geometry_msgs::msg::PoseStamped makePose(const std::string & frame_id)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame_id;
  pose.pose.position.x = 1.0;
  pose.pose.position.y = 2.0;
  pose.pose.position.z = 3.0;
  return pose;
}

geometry_msgs::msg::TwistStamped makeTwist(const std::string & frame_id)
{
  geometry_msgs::msg::TwistStamped twist;
  twist.header.frame_id = frame_id;
  twist.twist.linear.x = 0.5;
  return twist;
}

}  // namespace

TEST(PositionMotionTest, YawAngleFromAnAngle)
{
  TestBench bench;
  PositionMotion handler(bench.node.get());

  EXPECT_TRUE(
    handler.sendPositionCommandWithYawAngle(
      "earth", 1.0, 2.0, 3.0, 0.0, "earth", 0.5, 0.6, 0.7));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(poseAndTwistReceived(destinations, 1));
  EXPECT_EQ(destinations.requestedMode().control_mode, ControlMode::POSITION);
  EXPECT_EQ(destinations.requestedMode().yaw_mode, ControlMode::YAW_ANGLE);
  EXPECT_DOUBLE_EQ(destinations.pose_command_.pose.position.z, 3.0);
  EXPECT_DOUBLE_EQ(destinations.pose_command_.pose.orientation.w, 1.0);
  EXPECT_FLOAT_EQ(destinations.twist_command_.twist.linear.z, 0.7);
}

TEST(PositionMotionTest, YawAngleFromAQuaternion)
{
  TestBench bench;
  PositionMotion handler(bench.node.get());

  geometry_msgs::msg::Quaternion q;
  q.z = 1.0;
  q.w = 0.0;
  EXPECT_TRUE(
    handler.sendPositionCommandWithYawAngle(
      "earth", 1.0, 2.0, 3.0, q, "earth", 0.5, 0.6, 0.7));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(poseAndTwistReceived(destinations, 1));
  EXPECT_DOUBLE_EQ(destinations.pose_command_.pose.orientation.z, 1.0);
  EXPECT_EQ(destinations.requestedMode().yaw_mode, ControlMode::YAW_ANGLE);
}

TEST(PositionMotionTest, YawAngleFromMessages)
{
  TestBench bench;
  PositionMotion handler(bench.node.get());

  EXPECT_TRUE(handler.sendPositionCommandWithYawAngle(makePose("earth"), makeTwist("earth")));
  ASSERT_TRUE(poseAndTwistReceived(*bench.destinations, 1));
  EXPECT_DOUBLE_EQ(bench.destinations->pose_command_.pose.position.y, 2.0);

  EXPECT_FALSE(handler.sendPositionCommandWithYawAngle(makePose(""), makeTwist("earth")));
  EXPECT_FALSE(handler.sendPositionCommandWithYawAngle(makePose("earth"), makeTwist("")));
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 1);
}

TEST(PositionMotionTest, YawSpeedFromValues)
{
  TestBench bench;
  PositionMotion handler(bench.node.get());

  EXPECT_TRUE(
    handler.sendPositionCommandWithYawSpeed(
      "earth", 1.0, 2.0, 3.0, 0.3, "earth", 0.5, 0.6, 0.7));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(poseAndTwistReceived(destinations, 1));
  EXPECT_EQ(destinations.requestedMode().control_mode, ControlMode::POSITION);
  EXPECT_EQ(destinations.requestedMode().yaw_mode, ControlMode::YAW_SPEED);
  EXPECT_FLOAT_EQ(destinations.twist_command_.twist.angular.z, 0.3);
  EXPECT_DOUBLE_EQ(destinations.pose_command_.pose.position.x, 1.0);
}

TEST(PositionMotionTest, YawSpeedFromMessages)
{
  TestBench bench;
  PositionMotion handler(bench.node.get());

  EXPECT_TRUE(handler.sendPositionCommandWithYawSpeed(makePose("earth"), makeTwist("earth")));
  ASSERT_TRUE(poseAndTwistReceived(*bench.destinations, 1));
  EXPECT_EQ(bench.destinations->requestedMode().yaw_mode, ControlMode::YAW_SPEED);

  EXPECT_FALSE(handler.sendPositionCommandWithYawSpeed(makePose(""), makeTwist("earth")));
  EXPECT_FALSE(handler.sendPositionCommandWithYawSpeed(makePose("earth"), makeTwist("")));
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 1);
}

TEST(PositionMotionTest, NothingIsSentIfTheModeIsRejected)
{
  TestBench bench;
  bench.destinations->accept_mode_ = false;
  PositionMotion handler(bench.node.get());

  EXPECT_FALSE(handler.sendPositionCommandWithYawAngle(makePose("earth"), makeTwist("earth")));
  EXPECT_EQ(bench.destinations->reference_pose_commands_, 0);
  EXPECT_EQ(bench.destinations->reference_twist_commands_, 0);
}

TEST(PositionMotionTest, CommandFailsIfOnlyTheTwistIsRejected)
{
  // Only reachable through the stored references: the public overloads check both frames
  class ExposedPositionMotion : public PositionMotion
  {
public:
    using PositionMotion::PositionMotion;
    using PositionMotion::command_pose_msg_;
    using PositionMotion::command_twist_msg_;
  };

  TestBench bench;
  ExposedPositionMotion handler(bench.node.get());
  handler.command_pose_msg_ = makePose("earth");
  handler.command_twist_msg_ = makeTwist("");

  EXPECT_FALSE(handler.ownSendCommand());
  auto & destinations = *bench.destinations;
  EXPECT_TRUE(waitFor([&destinations]() {return destinations.reference_pose_commands_ > 0;}));
  EXPECT_EQ(destinations.reference_twist_commands_, 0);
}

}  // namespace motion_reference_handlers_test
}  // namespace as2

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
