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
 *  \file       motion_reference_handlers_gtest.cpp
 *  \brief      Tests for the destination of the motion references, either the motion
 *              controller or the aerial platform, and for what every handler shares:
 *              frame checks, control mode negotiation and the per node bus.
 *  \authors    Rafael Pérez Seguí
 *              Pedro Arias Pérez
 ********************************************************************************/

#include <memory>
#include <string>

#include "as2_motion_reference_handlers/basic_motion_references.hpp"
#include "as2_motion_reference_handlers/position_motion.hpp"
#include "gtest/gtest.h"
#include "mocks/destinations_mock.hpp"

namespace as2
{
namespace motion_reference_handlers_test
{

namespace
{

using as2_msgs::msg::ControlMode;

/**
 * @brief Base handler with its protected interface opened to the tests.
 */
class ExposedHandler : public motionReferenceHandlers::BasicMotionReferenceHandler
{
public:
  using BasicMotionReferenceHandler::BasicMotionReferenceHandler;
  using BasicMotionReferenceHandler::command_pose_msg_;
  using BasicMotionReferenceHandler::command_twist_msg_;
  using BasicMotionReferenceHandler::command_trajectory_msg_;
  using BasicMotionReferenceHandler::desired_control_mode_;
  using BasicMotionReferenceHandler::sendPoseCommand;
  using BasicMotionReferenceHandler::sendTwistCommand;
  using BasicMotionReferenceHandler::sendTrajectoryCommand;
  using BasicMotionReferenceHandler::sendThrustCommand;

  explicit ExposedHandler(as2::Node * node, const std::string & ns = "")
  : BasicMotionReferenceHandler(node, ns)
  {
    desired_control_mode_.control_mode = ControlMode::SPEED;
    desired_control_mode_.yaw_mode = ControlMode::YAW_SPEED;
    command_pose_msg_.header.frame_id = "earth";
    command_twist_msg_.header.frame_id = "earth";
    command_trajectory_msg_.header.frame_id = "earth";
  }
};

ControlMode makeMode(const uint8_t control_mode, const uint8_t yaw_mode)
{
  ControlMode mode;
  mode.control_mode = control_mode;
  mode.yaw_mode = yaw_mode;
  return mode;
}

int totalCommands(const DestinationsMock & destinations)
{
  return destinations.reference_pose_commands_ + destinations.reference_twist_commands_ +
         destinations.reference_thrust_commands_ + destinations.reference_trajectory_commands_ +
         destinations.actuator_pose_commands_ + destinations.actuator_twist_commands_ +
         destinations.actuator_thrust_commands_ + destinations.actuator_trajectory_commands_;
}

int totalModeRequests(const DestinationsMock & destinations)
{
  return destinations.platform_mode_requests_ + destinations.controller_mode_requests_;
}

}  // namespace

TEST(MotionReferenceHandlersTest, ActuatorCommandsGoToThePlatform)
{
  TestBench bench(true);
  motionReferenceHandlers::PositionMotion position_handler(bench.node.get());

  EXPECT_TRUE(
    position_handler.sendPositionCommandWithYawAngle(
      "earth", 1.0, 2.0, 3.0, 0.0, "earth", 0.5, 0.5, 0.5));

  auto & destinations = *bench.destinations;
  EXPECT_TRUE(
    waitFor(
      [&destinations]() {
        const bool pose_received = destinations.actuator_pose_commands_ > 0;
        const bool twist_received = destinations.actuator_twist_commands_ > 0;
        return pose_received && twist_received;
      }));

  // The mode is negotiated with the platform, and the commands reach it
  EXPECT_EQ(destinations.platform_mode_requests_, 1);
  EXPECT_EQ(destinations.controller_mode_requests_, 0);
  EXPECT_EQ(destinations.requestedMode().control_mode, ControlMode::POSITION);
  EXPECT_EQ(destinations.requestedMode().yaw_mode, ControlMode::YAW_ANGLE);
  EXPECT_EQ(destinations.pose_command_.pose.position.x, 1.0);

  // The motion controller is out of the chain
  EXPECT_EQ(destinations.reference_pose_commands_, 0);
  EXPECT_EQ(destinations.reference_twist_commands_, 0);
}

TEST(MotionReferenceHandlersTest, MotionReferencesGoToTheControllerByDefault)
{
  TestBench bench(false);
  motionReferenceHandlers::PositionMotion position_handler(bench.node.get());

  EXPECT_TRUE(
    position_handler.sendPositionCommandWithYawAngle(
      "earth", 1.0, 2.0, 3.0, 0.0, "earth", 0.5, 0.5, 0.5));

  auto & destinations = *bench.destinations;
  EXPECT_TRUE(
    waitFor(
      [&destinations]() {
        const bool pose_received = destinations.reference_pose_commands_ > 0;
        const bool twist_received = destinations.reference_twist_commands_ > 0;
        return pose_received && twist_received;
      }));

  // The mode is negotiated with the controller, and the commands reach it
  EXPECT_EQ(destinations.controller_mode_requests_, 1);
  EXPECT_EQ(destinations.platform_mode_requests_, 0);
  EXPECT_EQ(destinations.pose_command_.pose.position.x, 1.0);

  // The platform only gets commands through the controller
  EXPECT_EQ(destinations.actuator_pose_commands_, 0);
  EXPECT_EQ(destinations.actuator_twist_commands_, 0);
}

TEST(MotionReferenceHandlersTest, ReferencesWithoutFrameIdAreNotSent)
{
  TestBench bench;
  ExposedHandler handler(bench.node.get());
  handler.command_pose_msg_.header.frame_id = "";
  handler.command_twist_msg_.header.frame_id = "";
  handler.command_trajectory_msg_.header.frame_id = "";

  EXPECT_FALSE(handler.sendPoseCommand());
  EXPECT_FALSE(handler.sendTwistCommand());
  EXPECT_FALSE(handler.sendTrajectoryCommand());

  // Rejected before negotiating the mode
  EXPECT_EQ(totalModeRequests(*bench.destinations), 0);
}

TEST(MotionReferenceHandlersTest, ReferencesAreNotSentIfTheModeIsRejected)
{
  TestBench bench;
  bench.destinations->accept_mode_ = false;
  ExposedHandler handler(bench.node.get());

  EXPECT_FALSE(handler.sendPoseCommand());
  EXPECT_FALSE(handler.sendTwistCommand());
  EXPECT_FALSE(handler.sendTrajectoryCommand());
  EXPECT_FALSE(handler.sendThrustCommand());

  // Every send asks again, since no mode was settled
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 4);
  EXPECT_EQ(totalCommands(*bench.destinations), 0);
}

TEST(MotionReferenceHandlersTest, EveryReferenceIsSentOnceTheModeIsSettled)
{
  TestBench bench;
  ExposedHandler handler(bench.node.get());
  handler.command_trajectory_msg_.setpoints.resize(1);
  handler.command_trajectory_msg_.setpoints[0].position.x = 4.0;

  EXPECT_TRUE(handler.sendPoseCommand());
  EXPECT_TRUE(handler.sendTwistCommand());
  EXPECT_TRUE(handler.sendTrajectoryCommand());
  EXPECT_TRUE(handler.sendThrustCommand());

  auto & destinations = *bench.destinations;
  EXPECT_TRUE(
    waitFor(
      [&destinations]() {
        const bool pose_received = destinations.reference_pose_commands_ > 0;
        const bool twist_received = destinations.reference_twist_commands_ > 0;
        const bool trajectory_received = destinations.reference_trajectory_commands_ > 0;
        const bool thrust_received = destinations.reference_thrust_commands_ > 0;
        return pose_received && twist_received && trajectory_received && thrust_received;
      }));

  // The mode is negotiated once, and then kept while it does not change
  EXPECT_EQ(destinations.controller_mode_requests_, 1);
  EXPECT_EQ(destinations.requestedMode().control_mode, ControlMode::SPEED);
  EXPECT_EQ(destinations.requestedMode().yaw_mode, ControlMode::YAW_SPEED);
  EXPECT_EQ(destinations.trajectory_command_.setpoints[0].position.x, 4.0);
}

TEST(MotionReferenceHandlersTest, ModeChangeIsNegotiatedAgain)
{
  TestBench bench;
  ExposedHandler handler(bench.node.get());

  EXPECT_TRUE(handler.sendTwistCommand());
  handler.desired_control_mode_.yaw_mode = ControlMode::YAW_ANGLE;
  EXPECT_TRUE(handler.sendTwistCommand());

  EXPECT_EQ(bench.destinations->controller_mode_requests_, 2);
  EXPECT_EQ(bench.destinations->requestedMode().yaw_mode, ControlMode::YAW_ANGLE);
}

TEST(MotionReferenceHandlersTest, ModeReportedByTheControllerIsNotRequestedAgain)
{
  TestBench bench(false);
  bench.destinations->reportMode(makeMode(ControlMode::SPEED, ControlMode::YAW_SPEED));
  ExposedHandler handler(bench.node.get());
  bench.waitForInfo();

  EXPECT_TRUE(handler.sendTwistCommand());
  EXPECT_EQ(totalModeRequests(*bench.destinations), 0);
}

TEST(MotionReferenceHandlersTest, ModeReportedByThePlatformIsNotRequestedAgain)
{
  TestBench bench(true);
  bench.destinations->reportMode(makeMode(ControlMode::SPEED, ControlMode::YAW_SPEED));
  ExposedHandler handler(bench.node.get());
  bench.waitForInfo();

  EXPECT_TRUE(handler.sendTwistCommand());
  EXPECT_EQ(totalModeRequests(*bench.destinations), 0);
}

TEST(MotionReferenceHandlersTest, HandlersOfOneNodeShareTheActiveMode)
{
  TestBench bench;
  // Keep the info topic from telling the second handler the active mode
  bench.destinations->publish_info_ = false;

  ExposedHandler first_handler(bench.node.get());
  ExposedHandler second_handler(bench.node.get());

  EXPECT_TRUE(first_handler.sendTwistCommand());
  EXPECT_TRUE(second_handler.sendTwistCommand());

  // The second handler knows the mode the first settled
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 1);
}

TEST(MotionReferenceHandlersTest, BusIsRebuiltAfterItsLastHandlerIsGone)
{
  TestBench bench;
  bench.destinations->publish_info_ = false;

  {
    ExposedHandler handler(bench.node.get());
    EXPECT_TRUE(handler.sendTwistCommand());
  }

  // A new bus starts without an active mode, so it negotiates it again
  ExposedHandler handler(bench.node.get());
  EXPECT_TRUE(handler.sendTwistCommand());
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 2);
}

TEST(MotionReferenceHandlersTest, NamespacedHandlerUsesTheNamespacedTopics)
{
  TestBench bench(false, "drone0");
  ExposedHandler handler(bench.node.get(), "drone0");

  EXPECT_TRUE(handler.sendPoseCommand());

  auto & destinations = *bench.destinations;
  EXPECT_TRUE(waitFor([&destinations]() {return destinations.reference_pose_commands_ > 0;}));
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
