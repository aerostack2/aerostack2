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
 *  \file       trajectory_motion_gtest.cpp
 *  \brief      Tests for the TRAJECTORY motion reference handler.
 *  \authors    Pedro Arias Pérez
 ********************************************************************************/

#include <vector>

#include "as2_motion_reference_handlers/trajectory_motion.hpp"
#include "gtest/gtest.h"
#include "mocks/destinations_mock.hpp"

namespace as2
{
namespace motion_reference_handlers_test
{

using as2_msgs::msg::ControlMode;
using motionReferenceHandlers::TrajectoryMotion;

namespace
{

bool trajectoriesReceived(DestinationsMock & destinations, const int count)
{
  return waitFor(
    [&destinations, count]() {return destinations.reference_trajectory_commands_ >= count;});
}

}  // namespace

TEST(TrajectoryMotionTest, SetpointFromValues)
{
  TestBench bench;
  TrajectoryMotion handler(bench.node.get());

  EXPECT_TRUE(
    handler.sendTrajectoryCommandWithYawAngle(
      "earth", 1.0, 2.0, 3.0, 0.5, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(trajectoriesReceived(destinations, 1));
  EXPECT_EQ(destinations.requestedMode().control_mode, ControlMode::TRAJECTORY);
  EXPECT_EQ(destinations.requestedMode().yaw_mode, ControlMode::YAW_ANGLE);
  ASSERT_EQ(destinations.trajectory_command_.setpoints.size(), 1u);
  const auto & setpoint = destinations.trajectory_command_.setpoints[0];
  EXPECT_DOUBLE_EQ(setpoint.position.z, 3.0);
  EXPECT_DOUBLE_EQ(setpoint.yaw_angle, 0.5);
  EXPECT_DOUBLE_EQ(setpoint.twist.x, 4.0);
  EXPECT_DOUBLE_EQ(setpoint.acceleration.z, 9.0);

  // The next command overwrites the same setpoint instead of adding one
  EXPECT_TRUE(
    handler.sendTrajectoryCommandWithYawAngle(
      "earth", 10.0, 2.0, 3.0, 0.5, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0));
  ASSERT_TRUE(trajectoriesReceived(destinations, 2));
  ASSERT_EQ(destinations.trajectory_command_.setpoints.size(), 1u);
  EXPECT_DOUBLE_EQ(destinations.trajectory_command_.setpoints[0].position.x, 10.0);
}

TEST(TrajectoryMotionTest, SetpointWithoutFrameIdIsNotSent)
{
  TestBench bench;
  TrajectoryMotion handler(bench.node.get());

  EXPECT_FALSE(
    handler.sendTrajectoryCommandWithYawAngle(
      "", 1.0, 2.0, 3.0, 0.5, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0));
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 0);
}

TEST(TrajectoryMotionTest, SetpointFromStdVectors)
{
  TestBench bench;
  TrajectoryMotion handler(bench.node.get());

  const std::vector<double> positions = {1.0, 2.0, 3.0};
  const std::vector<double> velocities = {4.0, 5.0, 6.0};
  const std::vector<double> accelerations = {7.0, 8.0, 9.0};
  EXPECT_TRUE(
    handler.sendTrajectoryCommandWithYawAngle(
      "earth", 0.5, positions, velocities, accelerations));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(trajectoriesReceived(destinations, 1));
  const auto & setpoint = destinations.trajectory_command_.setpoints[0];
  EXPECT_DOUBLE_EQ(setpoint.position.y, 2.0);
  EXPECT_DOUBLE_EQ(setpoint.twist.z, 6.0);
  EXPECT_DOUBLE_EQ(setpoint.acceleration.x, 7.0);
}

TEST(TrajectoryMotionTest, SetpointFromEigenVectors)
{
  TestBench bench;
  TrajectoryMotion handler(bench.node.get());

  EXPECT_TRUE(
    handler.sendTrajectoryCommandWithYawAngle(
      "earth", 0.5, Eigen::Vector3d(1.0, 2.0, 3.0), Eigen::Vector3d(4.0, 5.0, 6.0),
      Eigen::Vector3d(7.0, 8.0, 9.0)));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(trajectoriesReceived(destinations, 1));
  const auto & setpoint = destinations.trajectory_command_.setpoints[0];
  EXPECT_DOUBLE_EQ(setpoint.position.x, 1.0);
  EXPECT_DOUBLE_EQ(setpoint.twist.y, 5.0);
  EXPECT_DOUBLE_EQ(setpoint.acceleration.z, 9.0);
}

TEST(TrajectoryMotionTest, SetpointsMessage)
{
  TestBench bench;
  TrajectoryMotion handler(bench.node.get());

  as2_msgs::msg::TrajectorySetpoints setpoints;
  setpoints.header.frame_id = "earth";
  setpoints.setpoints.resize(2);
  setpoints.setpoints[1].position.x = 2.0;
  EXPECT_TRUE(handler.sendTrajectorySetpoints(setpoints));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(trajectoriesReceived(destinations, 1));
  ASSERT_EQ(destinations.trajectory_command_.setpoints.size(), 2u);
  EXPECT_DOUBLE_EQ(destinations.trajectory_command_.setpoints[1].position.x, 2.0);

  setpoints.header.frame_id = "";
  EXPECT_FALSE(handler.sendTrajectorySetpoints(setpoints));
  EXPECT_EQ(destinations.controller_mode_requests_, 1);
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
