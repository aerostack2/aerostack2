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
 *  \file       acro_hover_motion_gtest.cpp
 *  \brief      Tests for the ACRO and HOVER motion reference handlers.
 *  \authors    Pedro Arias Pérez
 ********************************************************************************/

#include "as2_motion_reference_handlers/acro_motion.hpp"
#include "as2_motion_reference_handlers/hover_motion.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "gtest/gtest.h"
#include "mocks/destinations_mock.hpp"

namespace as2
{
namespace motion_reference_handlers_test
{

using as2_msgs::msg::ControlMode;
using motionReferenceHandlers::ACROMotion;
using motionReferenceHandlers::HoverMotion;

TEST(ACROMotionTest, ThrustAndAngularRates)
{
  TestBench bench;
  ACROMotion handler(bench.node.get());

  as2_msgs::msg::Thrust thrust;
  thrust.header.frame_id = "base_link";
  thrust.thrust = 9.8;
  geometry_msgs::msg::Vector3 angular_rates;
  angular_rates.x = 0.1;
  angular_rates.z = 0.3;
  EXPECT_TRUE(handler.sendACRO(thrust, angular_rates));

  auto & destinations = *bench.destinations;
  ASSERT_TRUE(
    waitFor(
      [&destinations]() {
        const bool thrust_received = destinations.reference_thrust_commands_ > 0;
        const bool twist_received = destinations.reference_twist_commands_ > 0;
        return thrust_received && twist_received;
      }));
  EXPECT_EQ(destinations.requestedMode().control_mode, ControlMode::BODY_RATES);
  EXPECT_EQ(destinations.requestedMode().yaw_mode, ControlMode::NONE);
  EXPECT_FLOAT_EQ(destinations.thrust_command_.thrust, 9.8);
  EXPECT_DOUBLE_EQ(destinations.twist_command_.twist.angular.z, 0.3);
  EXPECT_EQ(destinations.twist_command_.header.frame_id, "base_link");
}

TEST(ACROMotionTest, AngularRatesWithoutFrameIdAreNotSent)
{
  TestBench bench;
  ACROMotion handler(bench.node.get());

  // The thrust carries no frame to check, the angular rates do
  EXPECT_FALSE(handler.sendACRO(as2_msgs::msg::Thrust(), geometry_msgs::msg::Vector3()));
  EXPECT_EQ(bench.destinations->reference_twist_commands_, 0);
}

TEST(HoverMotionTest, HoverIsRequestedOnce)
{
  TestBench bench;
  HoverMotion handler(bench.node.get());

  EXPECT_TRUE(handler.sendHover());
  EXPECT_EQ(bench.destinations->requestedMode().control_mode, ControlMode::HOVER);
  EXPECT_EQ(bench.destinations->requestedMode().yaw_mode, ControlMode::NONE);

  EXPECT_TRUE(handler.sendHover());
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 1);
}

TEST(HoverMotionTest, HoverIsKeptWhateverItsYawMode)
{
  TestBench bench;
  ControlMode hover;
  hover.control_mode = ControlMode::HOVER;
  hover.yaw_mode = ControlMode::YAW_ANGLE;
  bench.destinations->reportMode(hover);
  HoverMotion handler(bench.node.get());
  bench.waitForInfo();

  EXPECT_TRUE(handler.sendHover());
  EXPECT_EQ(bench.destinations->controller_mode_requests_, 0);
}

TEST(ACROMotionTest, NothingIsSentIfTheModeIsRejected)
{
  TestBench bench;
  bench.destinations->accept_mode_ = false;
  ACROMotion handler(bench.node.get());

  as2_msgs::msg::Thrust thrust;
  thrust.header.frame_id = "base_link";
  EXPECT_FALSE(handler.sendACRO(thrust, geometry_msgs::msg::Vector3()));
  EXPECT_EQ(bench.destinations->reference_thrust_commands_, 0);
  EXPECT_EQ(bench.destinations->reference_twist_commands_, 0);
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
