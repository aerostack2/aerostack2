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
 *  \file       destinations_mock.hpp
 *  \brief      Test bench for the motion reference handlers: a node playing both
 *              destinations of the references, the aerial platform and the motion
 *              controller, and the node the handlers publish from.
 *  \authors    Rafael Pérez Seguí
 *              Pedro Arias Pérez
 ********************************************************************************/

#ifndef AS2_MOTION_REFERENCE_HANDLERS__TESTS__MOCKS__DESTINATIONS_MOCK_HPP_
#define AS2_MOTION_REFERENCE_HANDLERS__TESTS__MOCKS__DESTINATIONS_MOCK_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "as2_core/names/services.hpp"
#include "as2_core/names/topics.hpp"
#include "as2_core/node.hpp"
#include "as2_msgs/msg/control_mode.hpp"
#include "as2_msgs/msg/controller_info.hpp"
#include "as2_msgs/msg/platform_info.hpp"
#include "as2_msgs/msg/thrust.hpp"
#include "as2_msgs/msg/trajectory_setpoints.hpp"
#include "as2_msgs/srv/set_control_mode.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace as2
{
namespace motion_reference_handlers_test
{

using std::chrono_literals::operator""ms;

/**
 * @brief Node playing both destinations of the motion references, the aerial
 * platform and the motion controller, to tell which one the handlers talk to.
 *
 * Both answer the control mode request and report the active mode in their
 * info topic, which echoes the last requested mode unless a test overrides it.
 */
class DestinationsMock : public rclcpp::Node
{
public:
  // Answer given to every control mode request
  std::atomic_bool accept_mode_ = {true};
  // Without info, the handlers only know the modes they settled themselves
  std::atomic_bool publish_info_ = {true};

  std::atomic_int platform_mode_requests_ = {0};
  std::atomic_int controller_mode_requests_ = {0};

  std::atomic_int actuator_pose_commands_ = {0};
  std::atomic_int actuator_twist_commands_ = {0};
  std::atomic_int actuator_thrust_commands_ = {0};
  std::atomic_int actuator_trajectory_commands_ = {0};

  std::atomic_int reference_pose_commands_ = {0};
  std::atomic_int reference_twist_commands_ = {0};
  std::atomic_int reference_thrust_commands_ = {0};
  std::atomic_int reference_trajectory_commands_ = {0};

  // Last command received from either side. Written before its counter is
  // increased, so they are safe to read once the counter is seen
  geometry_msgs::msg::PoseStamped pose_command_;
  geometry_msgs::msg::TwistStamped twist_command_;
  as2_msgs::msg::Thrust thrust_command_;
  as2_msgs::msg::TrajectorySetpoints trajectory_command_;

private:
  std::mutex mode_mutex_;
  as2_msgs::msg::ControlMode requested_mode_;
  std::optional<as2_msgs::msg::ControlMode> reported_mode_;

  rclcpp::Service<as2_msgs::srv::SetControlMode>::SharedPtr platform_mode_srv_;
  rclcpp::Service<as2_msgs::srv::SetControlMode>::SharedPtr controller_mode_srv_;
  rclcpp::Publisher<as2_msgs::msg::PlatformInfo>::SharedPtr platform_info_pub_;
  rclcpp::Publisher<as2_msgs::msg::ControllerInfo>::SharedPtr controller_info_pub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr actuator_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr actuator_twist_sub_;
  rclcpp::Subscription<as2_msgs::msg::Thrust>::SharedPtr actuator_thrust_sub_;
  rclcpp::Subscription<as2_msgs::msg::TrajectorySetpoints>::SharedPtr actuator_trajectory_sub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr reference_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr reference_twist_sub_;
  rclcpp::Subscription<as2_msgs::msg::Thrust>::SharedPtr reference_thrust_sub_;
  rclcpp::Subscription<as2_msgs::msg::TrajectorySetpoints>::SharedPtr reference_trajectory_sub_;

  rclcpp::TimerBase::SharedPtr info_timer_;

public:
  explicit DestinationsMock(const std::string & ns = "")
  : rclcpp::Node("destinations_mock", ns)
  {
    platform_mode_srv_ = create_service<as2_msgs::srv::SetControlMode>(
      as2_names::services::platform::set_platform_control_mode,
      [this](
        const as2_msgs::srv::SetControlMode::Request::SharedPtr request,
        as2_msgs::srv::SetControlMode::Response::SharedPtr response) {
        response->success = answerModeRequest(request->control_mode);
        platform_mode_requests_++;
      });

    controller_mode_srv_ = create_service<as2_msgs::srv::SetControlMode>(
      as2_names::services::controller::set_control_mode,
      [this](
        const as2_msgs::srv::SetControlMode::Request::SharedPtr request,
        as2_msgs::srv::SetControlMode::Response::SharedPtr response) {
        response->success = answerModeRequest(request->control_mode);
        controller_mode_requests_++;
      });

    platform_info_pub_ = create_publisher<as2_msgs::msg::PlatformInfo>(
      as2_names::topics::platform::info, as2_names::topics::platform::qos);
    controller_info_pub_ = create_publisher<as2_msgs::msg::ControllerInfo>(
      as2_names::topics::controller::info, as2_names::topics::controller::qos_info);

    namespace actuator = as2_names::topics::actuator_command;
    namespace reference = as2_names::topics::motion_reference;
    actuator_pose_sub_ = subscribeTo(
      actuator::pose, actuator::qos, pose_command_,
      actuator_pose_commands_);
    actuator_twist_sub_ = subscribeTo(
      actuator::twist, actuator::qos, twist_command_,
      actuator_twist_commands_);
    actuator_thrust_sub_ = subscribeTo(
      actuator::thrust, actuator::qos, thrust_command_,
      actuator_thrust_commands_);
    actuator_trajectory_sub_ = subscribeTo(
      actuator::trajectory, actuator::qos,
      trajectory_command_, actuator_trajectory_commands_);
    reference_pose_sub_ = subscribeTo(
      reference::pose, reference::qos, pose_command_,
      reference_pose_commands_);
    reference_twist_sub_ = subscribeTo(
      reference::twist, reference::qos, twist_command_,
      reference_twist_commands_);
    reference_thrust_sub_ = subscribeTo(
      reference::thrust, reference::qos, thrust_command_,
      reference_thrust_commands_);
    reference_trajectory_sub_ = subscribeTo(
      reference::trajectory, reference::qos,
      trajectory_command_, reference_trajectory_commands_);

    info_timer_ = create_wall_timer(100ms, [this]() {publishInfo();});
  }

  /**
   * @brief Last control mode accepted by either destination.
   */
  as2_msgs::msg::ControlMode requestedMode()
  {
    std::lock_guard<std::mutex> lock(mode_mutex_);
    return requested_mode_;
  }

  /**
   * @brief Report a mode as active in the info topics, whatever was requested.
   */
  void reportMode(const as2_msgs::msg::ControlMode & mode)
  {
    std::lock_guard<std::mutex> lock(mode_mutex_);
    reported_mode_ = mode;
  }

  /**
   * @brief Number of info subscribers, the handler buses among them.
   */
  size_t infoSubscriptionCount() const
  {
    return platform_info_pub_->get_subscription_count() +
           controller_info_pub_->get_subscription_count();
  }

private:
  bool answerModeRequest(const as2_msgs::msg::ControlMode & mode)
  {
    if (!accept_mode_) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mode_mutex_);
    requested_mode_ = mode;
    return true;
  }

  void publishInfo()
  {
    if (!publish_info_) {
      return;
    }
    as2_msgs::msg::ControlMode mode;
    {
      std::lock_guard<std::mutex> lock(mode_mutex_);
      mode = reported_mode_.value_or(requested_mode_);
    }

    as2_msgs::msg::PlatformInfo platform_info;
    platform_info.header.stamp = now();
    platform_info.current_control_mode = mode;
    platform_info_pub_->publish(platform_info);

    as2_msgs::msg::ControllerInfo controller_info;
    controller_info.header.stamp = now();
    controller_info.input_control_mode = mode;
    controller_info_pub_->publish(controller_info);
  }

  template<typename MessageT>
  typename rclcpp::Subscription<MessageT>::SharedPtr subscribeTo(
    const std::string & topic, const rclcpp::QoS & qos, MessageT & last_message,
    std::atomic_int & counter)
  {
    return create_subscription<MessageT>(
      topic, qos, [&last_message, &counter](const typename MessageT::SharedPtr msg) {
        last_message = *msg;
        counter++;
      });
  }
};

/**
 * @brief Wait until a condition holds. The nodes are spun by the executor
 * thread of the test bench, not here.
 */
inline bool waitFor(const std::function<bool()> & condition, const int timeout_ms = 5000)
{
  for (int waited_ms = 0; waited_ms < timeout_ms; waited_ms += 10) {
    if (condition()) {return true;}
    std::this_thread::sleep_for(10ms);
  }
  return condition();
}

/**
 * @brief Wait until the destinations receive a number of pose and twist references.
 */
inline bool poseAndTwistReceived(DestinationsMock & destinations, const int count = 1)
{
  return waitFor(
    [&destinations, count]() {
      const bool pose_received = destinations.reference_pose_commands_ >= count;
      const bool twist_received = destinations.reference_twist_commands_ >= count;
      return pose_received && twist_received;
    });
}

/**
 * @brief Destinations mock and handler node, spun in a background thread for
 * the lifetime of the bench. Handlers must be destroyed before the bench, so
 * declare them after it.
 */
class TestBench
{
public:
  std::shared_ptr<DestinationsMock> destinations;
  std::shared_ptr<as2::Node> node;

private:
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread executor_thread_;

public:
  explicit TestBench(const bool use_actuator_commands = false, const std::string & ns = "")
  {
    destinations = std::make_shared<DestinationsMock>(ns);

    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.append_parameter_override("use_actuator_commands", use_actuator_commands);
    node = std::make_shared<as2::Node>("motion_reference_test_node", ns, options);

    executor_.add_node(destinations);
    executor_.add_node(node);
    executor_thread_ = std::thread([this]() {executor_.spin();});
  }

  ~TestBench()
  {
    executor_.cancel();
    executor_thread_.join();
  }

  /**
   * @brief Let the info topics reach the handler buses, so that the mode they
   * report is the one the handlers believe active.
   *
   * There is no signal for a handler having processed an info message, so
   * once every bus is matched this waits a few info periods.
   */
  void waitForInfo(const size_t buses = 1)
  {
    waitFor([this, buses]() {return destinations->infoSubscriptionCount() >= buses;});
    std::this_thread::sleep_for(500ms);
  }
};

}  // namespace motion_reference_handlers_test
}  // namespace as2

#endif  // AS2_MOTION_REFERENCE_HANDLERS__TESTS__MOCKS__DESTINATIONS_MOCK_HPP_
