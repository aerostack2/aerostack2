// Copyright 2025 Universidad Politécnica de Madrid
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
//    * Neither the name of the Universidad Politécnica de Madrid nor the names
//      of its contributors may be used to endorse or promote products derived
//      from this software without specific prior written permission.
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

/**
 * @file simple_ekf_integration_gtest.cpp
 *
 * Integration tests for the simple_ekf plugin loaded into a real
 * StateEstimator ROS2 node. Tests verify that the plugin loads, processes
 * messages, and produces TF output without crashing.
 */

#include <gtest/gtest.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <as2_msgs/msg/platform_info.hpp>
#include <as2_msgs/msg/thrust.hpp>
#include <as2_msgs/msg/u_int16_multi_array_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <mocap4r2_msgs/msg/rigid_bodies.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>

#include "as2_state_estimator/as2_state_estimator.hpp"

using namespace std::chrono_literals;

// The single update topic id declared by the shipped config/plugin_default.yaml. Tests that
// override its per-topic parameters must name it exactly, and an override aimed at a topic
// id that does not exist is silently ignored rather than rejected — so renaming the block in
// the YAML turns those tests green-but-vacuous or fails them for the wrong reason. Keeping
// the id here makes a rename a one-line change instead of a hunt through the file.
static constexpr const char * kDefaultUpdateTopicId = "posestamped1";

// ---------------------------------------------------------------------------
// Helper: create a StateEstimator node with the simple_ekf plugin
// ---------------------------------------------------------------------------

static std::shared_ptr<as2_state_estimator::StateEstimator> getSimpleEkfNode(
  const std::string & node_name_prefix = "test_simple_ekf",
  const std::vector<std::string> & extra_param_overrides = {})
{
  const std::string ns = node_name_prefix;
  const std::string package_path =
    ament_index_cpp::get_package_share_directory("as2_state_estimator");
  const std::string state_estimator_cfg = package_path + "/config/state_estimator_default.yaml";
  const std::string plugin_cfg =
    package_path + "/plugins/simple_ekf/config/plugin_default.yaml";

  std::vector<std::string> args = {
    "--ros-args",
    "-r", "__ns:=/" + ns,
    "-p", "namespace:=" + ns,
    "-p", "plugin_name:=simple_ekf",
    "--params-file", state_estimator_cfg,
    "--params-file", plugin_cfg,
  };
  // Individual -p overrides after --params-file take precedence over the file's values.
  for (const auto & override_arg : extra_param_overrides) {
    args.push_back("-p");
    args.push_back(override_arg);
  }

  auto opts = rclcpp::NodeOptions().arguments(args);
  auto node = std::make_shared<as2_state_estimator::StateEstimator>(opts);
  // The PluginWrapper calls StateEstimator::getInstance() to get the current node.
  // Since we created the node directly (not via getInstance()), we must register
  // it as the singleton so that the deferred setup() can find it.
  as2_state_estimator::StateEstimator::instance_ = node;
  return node;
}

// The shipped config leaves platform_topic empty (always offboard). Tests that publish
// PlatformInfo to drive the pre-flight correction subscribe to it with these overrides; it
// goes first, so a test's own platform_topic still wins.
static std::vector<std::string> withPlatformInfo(std::vector<std::string> overrides = {})
{
  overrides.insert(overrides.begin(), "simple_ekf.platform_topic:=platform/info");
  return overrides;
}

// Spin the executor for a fixed number of iterations. spin_some(duration) returns almost
// immediately when there is no ready work, so an explicit sleep is needed to guarantee each
// iteration actually consumes real wall-clock time (needed e.g. to let StateEstimator's 1s
// deferred setup() timer mature while nothing else is ready yet).
static void spinSome(
  rclcpp::executors::MultiThreadedExecutor & exec,
  int iterations = 10)
{
  for (int i = 0; i < iterations; ++i) {
    exec.spin_some(50ms);
    std::this_thread::sleep_for(50ms);
  }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

TEST(SimpleEkfIntegrationTest, PluginLoads_NoThrow)
{
  EXPECT_NO_THROW(getSimpleEkfNode("test_load"));
}

TEST(SimpleEkfIntegrationTest, PluginSpins_NoThrow)
{
  auto node = getSimpleEkfNode("test_spin");
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  EXPECT_NO_THROW(spinSome(exec, 5));
}

TEST(SimpleEkfIntegrationTest, ImuMessage_NodeDoesNotCrash)
{
  auto node = getSimpleEkfNode("test_imu");

  // Helper node to publish IMU messages
  auto pub_node = rclcpp::Node::make_shared("test_imu_publisher");
  auto imu_pub = pub_node->create_publisher<sensor_msgs::msg::Imu>(
    "/test_imu/sensor_measurements/imu", 10);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);

  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  sensor_msgs::msg::Imu imu;
  imu.header.stamp = pub_node->now();
  imu.header.frame_id = "imu";
  imu.linear_acceleration.x = 0.0;
  imu.linear_acceleration.y = 0.0;
  imu.linear_acceleration.z = 9.81;
  imu.angular_velocity.x = 0.0;
  imu.angular_velocity.y = 0.0;
  imu.angular_velocity.z = 0.0;
  // Identity orientation covariance
  imu.orientation_covariance[0] = -1.0;  // indicates orientation not estimated

  EXPECT_NO_THROW(
  {
    imu_pub->publish(imu);
    spinSome(exec, 10);
  });
}

// After publishing a PoseStamped in the "map" frame, earth→map TF must appear.
// The earth frame is global ("earth"); the map frame is namespaced ("test_pose/map").
TEST(SimpleEkfIntegrationTest, PoseStamped_SetsEarthToMap_TfAvailable)
{
  auto node = getSimpleEkfNode("test_pose");

  auto pub_node = rclcpp::Node::make_shared("test_pose_publisher");
  // Match the plugin's SensorDataQoS so publisher and subscriber are compatible
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/test_pose/ground_truth/pose", rclcpp::SensorDataQoS());
  auto imu_pub = pub_node->create_publisher<sensor_msgs::msg::Imu>(
    "/test_pose/sensor_measurements/imu", rclcpp::SensorDataQoS());

  // TF listener uses a dedicated node so it stays independent of the test node
  auto tf_node = rclcpp::Node::make_shared("test_pose_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);

  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  // Prepare messages upfront
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "test_pose/map";  // namespace-prefixed map frame
  pose.pose.orientation.w = 1.0;

  sensor_msgs::msg::Imu imu;
  imu.linear_acceleration.z = 9.81;
  imu.orientation_covariance[0] = -1.0;

  // Spin in a loop (up to 2 s), publishing on every iteration until TF appears.
  // Re-publishing ensures the message is sent after subscriptions are matched.
  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    pose.header.stamp = pub_node->now();
    imu.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    imu_pub->publish(imu);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform(
      "test_pose/map", "earth", tf2::TimePointZero);
  }

  EXPECT_TRUE(tf_available) << "earth→map TF should be available after publishing first pose";
}

// The default config only declares a single PoseStamped update topic, so every non-pose
// message type has to be wired in explicitly through parameter overrides.
static std::vector<std::string> mocapUpdateTopicOverrides()
{
  return {
    "simple_ekf.update_topics:=[mocap]",
    "simple_ekf.mocap.topic:=mocap/rigid_bodies",
    "simple_ekf.mocap.type:=mocap4r2_msgs/msg/RigidBodies",
    // Passed as a bare integer on purpose: exercises the int→string fallback in onSetup().
    "simple_ekf.mocap.rigid_body_name:=33",
    "simple_ekf.mocap.set_earth_map:=true",
    "simple_ekf.mocap.use_message_covariance:=false",
  };
}

// Mocap poses are treated as being in the earth frame, so the first accepted rigid body
// pose sets the earth→map transform.
TEST(SimpleEkfIntegrationTest, Mocap_ValidPose_SetsEarthToMapToPose)
{
  const std::string ns = "test_mocap_valid";
  auto node = getSimpleEkfNode(ns, mocapUpdateTopicOverrides());
  auto pub_node = rclcpp::Node::make_shared("test_mocap_valid_pub");
  auto mocap_pub = pub_node->create_publisher<mocap4r2_msgs::msg::RigidBodies>(
    "/" + ns + "/mocap/rigid_bodies", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared("test_mocap_valid_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  mocap4r2_msgs::msg::RigidBody body;
  body.rigid_body_name = "33";
  body.pose.position.x = 1.0;
  body.pose.position.y = 2.0;
  body.pose.position.z = 3.0;
  body.pose.orientation.w = 1.0;

  const std::string map_frame = ns + "/map";

  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    mocap4r2_msgs::msg::RigidBodies msg;
    msg.header.stamp = pub_node->now();
    msg.rigidbodies.push_back(body);
    mocap_pub->publish(msg);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", map_frame, tf2::TimePointZero);
  }

  ASSERT_TRUE(tf_available) << "earth→map TF should be available after a valid mocap pose";

  auto earth_to_map = tf_buffer->lookupTransform("earth", map_frame, tf2::TimePointZero);
  EXPECT_NEAR(earth_to_map.transform.translation.x, 1.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.y, 2.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.z, 3.0, 1e-6);
}

// All-zero poses are the mocap "body not detected" sentinel: they must never reach the EKF,
// so earth→map must stay unset (which is only observable now that a mocap topic exists).
TEST(SimpleEkfIntegrationTest, Mocap_OnlyZeroPoses_EarthToMapNeverSet)
{
  const std::string ns = "test_mocap_zero";
  auto node = getSimpleEkfNode(ns, mocapUpdateTopicOverrides());
  auto pub_node = rclcpp::Node::make_shared("test_mocap_zero_pub");
  auto mocap_pub = pub_node->create_publisher<mocap4r2_msgs::msg::RigidBodies>(
    "/" + ns + "/mocap/rigid_bodies", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared("test_mocap_zero_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  mocap4r2_msgs::msg::RigidBody body;
  body.rigid_body_name = "33";
  // All-zero pose: position=(0,0,0), orientation=(0,0,0,0)
  body.pose.orientation.w = 0.0;

  for (int i = 0; i < 5; ++i) {
    mocap4r2_msgs::msg::RigidBodies msg;
    msg.header.stamp = pub_node->now();
    msg.rigidbodies.push_back(body);
    mocap_pub->publish(msg);
    spinSome(exec, 5);
  }

  EXPECT_FALSE(tf_buffer->canTransform("earth", ns + "/map", tf2::TimePointZero)) <<
    "all-zero mocap poses must be rejected, leaving earth→map unset";
}

// A rigid body name that never matches must be ignored entirely.
TEST(SimpleEkfIntegrationTest, Mocap_NonMatchingName_EarthToMapNeverSet)
{
  const std::string ns = "test_mocap_wrong_name";
  auto node = getSimpleEkfNode(ns, mocapUpdateTopicOverrides());
  auto pub_node = rclcpp::Node::make_shared("test_mocap_wrong_name_pub");
  auto mocap_pub = pub_node->create_publisher<mocap4r2_msgs::msg::RigidBodies>(
    "/" + ns + "/mocap/rigid_bodies", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared("test_mocap_wrong_name_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  mocap4r2_msgs::msg::RigidBody body;
  body.rigid_body_name = "99";  // configured name is "33"
  body.pose.position.x = 1.0;
  body.pose.position.y = 2.0;
  body.pose.position.z = 3.0;
  body.pose.orientation.w = 1.0;

  for (int i = 0; i < 5; ++i) {
    mocap4r2_msgs::msg::RigidBodies msg;
    msg.header.stamp = pub_node->now();
    msg.rigidbodies.push_back(body);
    mocap_pub->publish(msg);
    spinSome(exec, 5);
  }

  EXPECT_FALSE(tf_buffer->canTransform("earth", ns + "/map", tf2::TimePointZero)) <<
    "a non-matching rigid body name must leave earth→map unset";
}

// nav_msgs/msg/Odometry update topic. The pose arrives in the map frame, so earth→map is the
// inverse of the measured map→drone pose.
TEST(SimpleEkfIntegrationTest, Odometry_SetsEarthToMapAsInverseOfPose)
{
  const std::string ns = "test_odom";
  auto node = getSimpleEkfNode(
    ns, {
    "simple_ekf.update_topics:=[odom]",
    "simple_ekf.odom.topic:=sensor_measurements/odom",
    "simple_ekf.odom.type:=nav_msgs/msg/Odometry",
    "simple_ekf.odom.set_earth_map:=true",
    "simple_ekf.odom.use_message_covariance:=false",
  });
  auto pub_node = rclcpp::Node::make_shared("test_odom_pub");
  auto odom_pub = pub_node->create_publisher<nav_msgs::msg::Odometry>(
    "/" + ns + "/sensor_measurements/odom", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared("test_odom_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  const std::string map_frame = ns + "/map";

  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = map_frame;
  odom.child_frame_id = ns + "/base_link";
  odom.pose.pose.position.x = 1.0;
  odom.pose.pose.position.y = 2.0;
  odom.pose.pose.position.z = 3.0;
  odom.pose.pose.orientation.w = 1.0;

  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    odom.header.stamp = pub_node->now();
    odom_pub->publish(odom);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", map_frame, tf2::TimePointZero);
  }

  ASSERT_TRUE(tf_available) << "earth→map TF should be available after the first odometry message";

  // Identity rotation, so the inverse of (1,2,3) is simply (-1,-2,-3).
  auto earth_to_map = tf_buffer->lookupTransform("earth", map_frame, tf2::TimePointZero);
  EXPECT_NEAR(earth_to_map.transform.translation.x, -1.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.y, -2.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.z, -3.0, 1e-6);
}

TEST(SimpleEkfIntegrationTest, PoseWithCovariance_SetsEarthToMapAsInverseOfPose)
{
  const std::string ns = "test_pose_cov";
  auto node = getSimpleEkfNode(
    ns, {
    "simple_ekf.update_topics:=[pose_cov]",
    "simple_ekf.pose_cov.topic:=self_localization/pose_cov",
    "simple_ekf.pose_cov.type:=geometry_msgs/msg/PoseWithCovarianceStamped",
    "simple_ekf.pose_cov.set_earth_map:=true",
    // use_message_covariance=true exercises the multiplier branch of getCovarianceWithConfig
    "simple_ekf.pose_cov.use_message_covariance:=true",
  });
  auto pub_node = rclcpp::Node::make_shared("test_pose_cov_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/" + ns + "/self_localization/pose_cov", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared("test_pose_cov_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  const std::string map_frame = ns + "/map";

  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id = map_frame;
  pose.pose.pose.position.x = 4.0;
  pose.pose.pose.position.y = 5.0;
  pose.pose.pose.position.z = 6.0;
  pose.pose.pose.orientation.w = 1.0;
  pose.pose.covariance.fill(1e-4);

  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", map_frame, tf2::TimePointZero);
  }

  ASSERT_TRUE(tf_available) << "earth→map TF should be available after the first pose message";

  auto earth_to_map = tf_buffer->lookupTransform("earth", map_frame, tf2::TimePointZero);
  EXPECT_NEAR(earth_to_map.transform.translation.x, -4.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.y, -5.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.z, -6.0, 1e-6);
}

// A first pose already expressed in the earth frame gives earth→map its position and yaw,
// unlike a map-frame pose which is inverted (setEarthToMapFromFirstPose's other branch).
TEST(SimpleEkfIntegrationTest, PoseStamped_EarthFrame_SetsEarthToMapFromIt)
{
  const std::string ns = "test_pose_earth";
  auto node = getSimpleEkfNode(ns);
  auto pub_node = rclcpp::Node::make_shared("test_pose_earth_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared("test_pose_earth_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  const std::string map_frame = ns + "/map";

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.position.x = 7.0;
  pose.pose.position.y = 8.0;
  pose.pose.position.z = 9.0;
  pose.pose.orientation.w = 1.0;

  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", map_frame, tf2::TimePointZero);
  }

  ASSERT_TRUE(tf_available) << "earth→map TF should be available after the first pose message";

  auto earth_to_map = tf_buffer->lookupTransform("earth", map_frame, tf2::TimePointZero);
  EXPECT_NEAR(earth_to_map.transform.translation.x, 7.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.y, 8.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.translation.z, 9.0, 1e-6);
}

// The earth→map a node takes from a first pose in the earth frame, rolled 0.1 rad.
static geometry_msgs::msg::TransformStamped earthToMapFromRolledFirstPose(
  const std::string & ns, const std::vector<std::string> & extra_param_overrides = {})
{
  auto node = getSimpleEkfNode(ns, extra_param_overrides);
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared(ns + "_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  spinSome(exec, 30);

  const std::string map_frame = ns + "/map";

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.orientation.x = std::sin(0.05);
  pose.pose.orientation.w = std::cos(0.05);

  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", map_frame, tf2::TimePointZero);
  }

  EXPECT_TRUE(tf_available) << "earth→map TF should be available after the first pose message";
  return tf_buffer->lookupTransform("earth", map_frame, tf2::TimePointZero);
}

TEST(SimpleEkfIntegrationTest, PoseStamped_EarthFrame_FixMapAttitudeIsOnByDefault)
{
  const auto earth_to_map = earthToMapFromRolledFirstPose("test_fix_map_attitude_default");
  EXPECT_NEAR(earth_to_map.transform.rotation.x, 0.0, 1e-6);
  EXPECT_NEAR(earth_to_map.transform.rotation.w, 1.0, 1e-6);
}

TEST(SimpleEkfIntegrationTest, PoseStamped_EarthFrame_FixMapAttitudeOffKeepsTheRoll)
{
  const auto earth_to_map = earthToMapFromRolledFirstPose(
    "test_fix_map_attitude_off", {"simple_ekf.earth_map_transform.fix_map_attitude:=false"});
  EXPECT_NEAR(earth_to_map.transform.rotation.x, std::sin(0.05), 1e-6);
  EXPECT_NEAR(earth_to_map.transform.rotation.w, std::cos(0.05), 1e-6);
}

// setEarthToMapFromFirstPose only accepts the earth and map frames; anything else is refused.
TEST(SimpleEkfIntegrationTest, PoseStamped_UnknownFrame_EarthToMapNeverSet)
{
  const std::string ns = "test_pose_bad_frame";
  auto node = getSimpleEkfNode(ns);
  auto pub_node = rclcpp::Node::make_shared("test_pose_bad_frame_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());

  auto tf_node = rclcpp::Node::make_shared("test_pose_bad_frame_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = ns + "/odom";  // neither earth nor map
  pose.pose.position.x = 1.0;
  pose.pose.orientation.w = 1.0;

  for (int i = 0; i < 5; ++i) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 5);
  }

  EXPECT_FALSE(tf_buffer->canTransform("earth", ns + "/map", tf2::TimePointZero)) <<
    "a pose in an unsupported frame must not establish earth→map";
}

TEST(SimpleEkfIntegrationTest, PlatformInfoOffboardFalse_NodeDoesNotCrash)
{
  auto node = getSimpleEkfNode("test_offboard", withPlatformInfo());
  auto pub_node = rclcpp::Node::make_shared("test_offboard_pub");

  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/test_offboard/platform/info", 10);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  as2_msgs::msg::PlatformInfo info;
  info.offboard = false;

  EXPECT_NO_THROW(
  {
    info_pub->publish(info);
    // Spin long enough for the timer callback to fire (timer_hz=100 → 10ms per tick)
    spinSome(exec, 20);
  });
}

// ---------------------------------------------------------------------------
// Pre-offboard zero-pose correction and its one-way latch
//
// While the drone has never been offboard, timerCallback() corrects the EKF to (0,0,0) on
// every tick (timer_hz=100) and publishes the result. Each of those publishes emits one
// message on the plugin debug topic, so the *rate* of that topic is a direct, numeric-free
// observable of whether the correction is running.
//
// Note on counting: spin_some() takes at most one message per subscription per call, so the
// observed count saturates at the number of spinSome() iterations. That is fine here — the
// assertions only need to separate "a message nearly every iteration" from "almost none".
// ---------------------------------------------------------------------------

// Publish a first pose in the earth frame so that earth→map gets established (the correction
// is gated on earth_to_map_set_), then return once the plugin has provably processed it.
static bool establishEarthToMap(
  rclcpp::executors::MultiThreadedExecutor & exec,
  const rclcpp::Node::SharedPtr & pub_node,
  const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & pose_pub,
  const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
  const std::string & map_frame)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.orientation.w = 1.0;

  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", map_frame, tf2::TimePointZero);
  }
  return tf_available;
}

TEST(SimpleEkfIntegrationTest, OffboardLatch_ZeroPoseCorrectionStopsForeverAfterFirstOffboard)
{
  const std::string ns = "test_offboard_latch";
  auto node = getSimpleEkfNode(ns, withPlatformInfo());
  auto pub_node = rclcpp::Node::make_shared("test_offboard_latch_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared("test_offboard_latch_sub");
  int debug_pose_count = 0;
  auto debug_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/state_estimation/simple_ekf/pose", 10,
    [&debug_pose_count](geometry_msgs::msg::PoseStamped::SharedPtr) {debug_pose_count++;});

  auto tf_node = rclcpp::Node::make_shared("test_offboard_latch_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  ASSERT_TRUE(establishEarthToMap(exec, pub_node, pose_pub, tf_buffer, ns + "/map"));

  // Phase 1: never offboard — the 100 Hz correction should be running.
  constexpr int kIterations = 10;
  debug_pose_count = 0;
  spinSome(exec, kIterations);
  const int count_before_offboard = debug_pose_count;
  EXPECT_GE(count_before_offboard, kIterations / 2) <<
    "pre-offboard zero-pose correction should publish continuously";

  // Phase 2: go offboard once, then drop back out of offboard (e.g. after landing).
  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }
  info.offboard = false;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  // Phase 3: the correction must stay off, even though offboard is false again.
  debug_pose_count = 0;
  spinSome(exec, kIterations);
  EXPECT_LE(debug_pose_count, 3) <<
    "once the drone has been offboard, the zero-pose correction must never come back "
    "(saw " << debug_pose_count << " publishes)";
}

// use_arm=true makes the reset logic follow PlatformInfo.armed instead of .offboard.
TEST(SimpleEkfIntegrationTest, UseArm_ArmedStopsZeroPoseCorrection)
{
  const std::string ns = "test_use_arm";
  auto node = getSimpleEkfNode(ns, withPlatformInfo({"simple_ekf.use_arm:=true"}));
  auto pub_node = rclcpp::Node::make_shared("test_use_arm_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared("test_use_arm_sub");
  int debug_pose_count = 0;
  auto debug_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/state_estimation/simple_ekf/pose", 10,
    [&debug_pose_count](geometry_msgs::msg::PoseStamped::SharedPtr) {debug_pose_count++;});

  auto tf_node = rclcpp::Node::make_shared("test_use_arm_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  ASSERT_TRUE(establishEarthToMap(exec, pub_node, pose_pub, tf_buffer, ns + "/map"));

  constexpr int kIterations = 10;
  debug_pose_count = 0;
  spinSome(exec, kIterations);
  EXPECT_GE(debug_pose_count, kIterations / 2) <<
    "zero-pose correction should run while disarmed";

  // armed=true with offboard=false: only the armed flag may be consulted when use_arm=true.
  as2_msgs::msg::PlatformInfo info;
  info.armed = true;
  info.offboard = false;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  debug_pose_count = 0;
  spinSome(exec, kIterations);
  EXPECT_LE(debug_pose_count, 3) <<
    "with use_arm=true, armed=true must stop the zero-pose correction even though "
    "offboard is false (saw " << debug_pose_count << " publishes)";
}

// ---------------------------------------------------------------------------
// update_rate_hz throttling
// ---------------------------------------------------------------------------

// Publish `n_poses` poses ~100 ms apart and count how many reach the EKF, observed via the
// plugin debug topic. Offboard is asserted first so the 100 Hz zero-pose correction is off
// and every debug message can only come from an accepted pose update.
static int countAcceptedPoseUpdates(
  const std::string & ns,
  const std::vector<std::string> & overrides,
  int n_poses)
{
  auto node = getSimpleEkfNode(ns, withPlatformInfo(overrides));
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  int debug_pose_count = 0;
  auto debug_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/state_estimation/simple_ekf/pose", 10,
    [&debug_pose_count](geometry_msgs::msg::PoseStamped::SharedPtr) {debug_pose_count++;});

  auto tf_node = rclcpp::Node::make_shared(ns + "_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  exec.add_node(tf_node);
  // Give the StateEstimator's 1s deferred setup() timer time to fire (plugin subscriptions
  // aren't created until then) before publishing anything.
  spinSome(exec, 30);

  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  if (!establishEarthToMap(exec, pub_node, pose_pub, tf_buffer, ns + "/map")) {
    return -1;
  }

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.orientation.w = 1.0;

  debug_pose_count = 0;
  for (int i = 0; i < n_poses; ++i) {
    pose.pose.position.x = 0.01 * i;
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 2);  // ~100 ms between poses
  }
  spinSome(exec, 4);
  return debug_pose_count;
}

// Same message rate, with and without update_rate_hz: the capped run must let through
// materially fewer updates.
TEST(SimpleEkfIntegrationTest, UpdateRateHz_ThrottlesPoseUpdates)
{
  constexpr int kPoses = 20;  // published at ~10 Hz, so ~2 s of data

  const int unthrottled = countAcceptedPoseUpdates("test_no_throttle", {}, kPoses);
  ASSERT_GE(unthrottled, 0) << "earth→map should have been established (unthrottled run)";

  const int throttled = countAcceptedPoseUpdates(
    "test_throttle",
    {std::string("simple_ekf.") + kDefaultUpdateTopicId + ".update_rate_hz:=2.0"}, kPoses);
  ASSERT_GE(throttled, 0) << "earth→map should have been established (throttled run)";

  EXPECT_GT(unthrottled, 12) <<
    "without a cap, nearly every published pose should reach the EKF";
  EXPECT_GT(throttled, 0) << "throttling must not block updates entirely";
  EXPECT_LT(throttled, unthrottled / 2) <<
    "a 2 Hz cap on a ~10 Hz stream should drop most updates "
    "(throttled=" << throttled << ", unthrottled=" << unthrottled << ")";
}

// ---------------------------------------------------------------------------
// Output smoothing (map_odom_alpha) and internal EKF debug topics
// ---------------------------------------------------------------------------

// Samples of the internal (raw) and external (smoothed) published x position, taken
// shortly after a measurement jump and again once the blend has had time to converge.
struct SmoothingSamples
{
  bool valid = false;
  double internal_early = 0.0;
  double external_early = 0.0;
  double internal_late = 0.0;
  double external_late = 0.0;
};

// With the default initial_covariance of 0.0 the Kalman gain is zero, the state never
// moves and map→odom stays at identity — there would be nothing to smooth. Opening the
// covariance up makes a pose measurement actually move the filter.
//
// Note on timing: the EMA steps in the plugin's timer callback, and the executor only
// runs that timer while spin_some() is executing. spinSome() sleeps between calls, so in
// this harness the timer fires roughly ONCE per spinSome() iteration regardless of
// timer_hz — the blend advances by about one step per iteration, not by timer_hz/10.
static std::vector<std::string> smoothingOverrides(const std::string & alpha)
{
  return {
    "simple_ekf.initial_covariance.position:=1.0",
    "simple_ekf.initial_covariance.velocity:=1.0",
    "simple_ekf.initial_covariance.orientation:=1.0",
    "simple_ekf.map_odom_alpha:=" + alpha,
    "simple_ekf.internal_ekf_debug_topics:=debug/internal_ekf_state",
  };
}

// Establish earth→map at the origin, then step the measurement to x = 1.0 and watch the
// internal debug pose and the external self_localization pose diverge and re-converge.
static SmoothingSamples probeOutputSmoothing(
  const std::string & ns,
  const std::string & alpha)
{
  SmoothingSamples out;

  auto node = getSimpleEkfNode(ns, withPlatformInfo(smoothingOverrides(alpha)));
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  geometry_msgs::msg::PoseStamped::SharedPtr internal_pose;
  geometry_msgs::msg::PoseStamped::SharedPtr external_pose;
  auto internal_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/debug/internal_ekf_state/pose", 10,
    [&internal_pose](geometry_msgs::msg::PoseStamped::SharedPtr msg) {internal_pose = msg;});
  auto external_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/self_localization/pose", rclcpp::SensorDataQoS(),
    [&external_pose](geometry_msgs::msg::PoseStamped::SharedPtr msg) {external_pose = msg;});

  auto tf_node = rclcpp::Node::make_shared(ns + "_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below, so the listener must not
  // also spin it on an internal background thread (double-spinning the same node crashes).
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  exec.add_node(tf_node);
  spinSome(exec, 30);

  // Go offboard first, otherwise the 100 Hz pre-offboard zero-pose correction keeps
  // dragging the filter back to the origin and fights the measurements below.
  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  if (!establishEarthToMap(exec, pub_node, pose_pub, tf_buffer, ns + "/map")) {
    return out;
  }

  // Step the measurement to x = 1.0 and hold it there. Each message both re-anchors the
  // EKF and triggers a publishState(), which is what refreshes the observed topics —
  // the EMA itself steps independently, on the timer.
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.orientation.w = 1.0;
  pose.pose.position.x = 1.0;

  // Four cycles, not one: publishState() reads whatever the timer last blended, so the
  // published state trails the blend by up to two cycles here. In flight this is bounded
  // by one timer period (publishState runs at IMU rate, well above timer_hz); it only
  // matters in this harness because publishes are driven by sparse pose messages.
  for (int i = 0; i < 4; ++i) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 1);
  }
  if (!internal_pose || !external_pose) {
    return out;
  }
  out.internal_early = internal_pose->pose.position.x;
  out.external_early = external_pose->pose.position.x;

  for (int i = 0; i < 40; ++i) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 1);
  }
  out.internal_late = internal_pose->pose.position.x;
  out.external_late = external_pose->pose.position.x;
  out.valid = true;
  return out;
}

// map_odom_alpha = 1.0 is the documented bypass: the new value gets full weight, so the
// published state tracks the raw internal EKF state with no ramp.
TEST(SimpleEkfIntegrationTest, MapOdomAlpha_Disabled_PublishesRawState)
{
  const auto s = probeOutputSmoothing("test_alpha_off", "1.0");
  ASSERT_TRUE(s.valid) << "earth→map and both pose topics should have been established";

  EXPECT_GT(s.internal_early, 0.5) <<
    "the EKF should have absorbed most of the 1.0 m measurement jump immediately";
  EXPECT_GT(s.external_early, 0.5 * s.internal_early) <<
    "with smoothing disabled the published state should not lag behind the internal one "
    "(internal=" << s.internal_early << ", external=" << s.external_early << ")";
  EXPECT_NEAR(s.external_late, s.internal_late, 1e-6) <<
    "once settled, the published state must equal the internal one exactly";
}

// With smoothing on, the internal state takes the jump at full magnitude while the
// published state ramps towards it, then catches up.
TEST(SimpleEkfIntegrationTest, MapOdomAlpha_SpreadsCorrectionOverTime)
{
  const auto s = probeOutputSmoothing("test_alpha_on", "0.1");
  ASSERT_TRUE(s.valid) << "earth→map and both pose topics should have been established";

  EXPECT_GT(s.internal_early, 0.5) <<
    "the internal EKF state should take the correction at full magnitude straight away";
  EXPECT_LT(s.external_early, 0.5 * s.internal_early) <<
    "the published state should still be well behind the internal one shortly after the "
    "jump (internal=" << s.internal_early << ", external=" << s.external_early << ")";

  EXPECT_NEAR(s.external_late, s.internal_late, 0.05) <<
    "after several time constants the published state should have caught up "
    "(internal=" << s.internal_late << ", external=" << s.external_late << ")";
}

// alpha = 0.0 weights the new value at zero, i.e. it would freeze the published state
// forever, so setup() must reject it and fall back to the 0.1 default. Pinned because
// this is the one value whose meaning inverted: it used to be the valid bypass.
TEST(SimpleEkfIntegrationTest, MapOdomAlpha_ZeroFallsBackToDefault)
{
  const auto s = probeOutputSmoothing("test_alpha_zero", "0.0");
  ASSERT_TRUE(s.valid) << "earth→map and both pose topics should have been established";

  EXPECT_LT(s.external_early, 0.5 * s.internal_early) <<
    "the fallback should smooth like the 0.1 default, not pass through "
    "(internal=" << s.internal_early << ", external=" << s.external_early << ")";
  EXPECT_NEAR(s.external_late, s.internal_late, 0.05) <<
    "and it must still converge — a frozen output would never catch up "
    "(internal=" << s.internal_late << ", external=" << s.external_late << ")";
}

// internal_ekf_debug_topics defaults to "", which must create no publishers at all.
TEST(SimpleEkfIntegrationTest, InternalDebugTopics_AbsentByDefault)
{
  const std::string ns = "test_internal_debug_off";
  auto node = getSimpleEkfNode(ns);

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(sub_node);
  spinSome(exec, 30);

  EXPECT_EQ(sub_node->count_publishers("/" + ns + "/debug/internal_ekf_state/pose"), 0u);
  EXPECT_EQ(sub_node->count_publishers("/" + ns + "/debug/internal_ekf_state/twist"), 0u);
  EXPECT_EQ(sub_node->count_publishers("/" + ns + "/debug/internal_ekf_state/map_to_odom"), 0u);
}

// ...and that setting it creates all three.
TEST(SimpleEkfIntegrationTest, InternalDebugTopics_CreatedWhenConfigured)
{
  const std::string ns = "test_internal_debug_on";
  auto node = getSimpleEkfNode(
    ns, {"simple_ekf.internal_ekf_debug_topics:=debug/internal_ekf_state"});

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(sub_node);
  spinSome(exec, 30);

  EXPECT_EQ(sub_node->count_publishers("/" + ns + "/debug/internal_ekf_state/pose"), 1u);
  EXPECT_EQ(sub_node->count_publishers("/" + ns + "/debug/internal_ekf_state/twist"), 1u);
  EXPECT_EQ(sub_node->count_publishers("/" + ns + "/debug/internal_ekf_state/map_to_odom"), 1u);
}

// ---------------------------------------------------------------------------
// is_odometry: parameter resolution
// ---------------------------------------------------------------------------

static std::vector<std::string> odometryUpdateTopicOverrides()
{
  return {
    "simple_ekf.update_topics:=[odom]",
    "simple_ekf.odom.topic:=sensor_measurements/odom",
    "simple_ekf.odom.type:=nav_msgs/msg/Odometry",
    "simple_ekf.odom.set_earth_map:=true",
    "simple_ekf.odom.use_message_covariance:=false",
  };
}

// Build a node, let the deferred setup() run, and read back what the plugin resolved
// simple_ekf.<topic_id>.is_odometry to. The plugin declares the parameter on both the
// "user set it" and "use the type default" paths, so it is always readable.
static bool resolvedIsOdometry(
  const std::string & ns,
  const std::string & topic_id,
  const std::vector<std::string> & overrides)
{
  auto node = getSimpleEkfNode(ns, overrides);
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  spinSome(exec, 30);

  bool value = false;
  EXPECT_TRUE(node->get_parameter("simple_ekf." + topic_id + ".is_odometry", value))
    << "the plugin must always declare " << topic_id << ".is_odometry";
  return value;
}

TEST(SimpleEkfIntegrationTest, IsOdometry_TypeDefault_FalseForPoseStamped)
{
  EXPECT_FALSE(resolvedIsOdometry("test_isodom_param_pose", kDefaultUpdateTopicId, {}));
}

TEST(SimpleEkfIntegrationTest, IsOdometry_TypeDefault_TrueForOdometry)
{
  EXPECT_TRUE(
    resolvedIsOdometry("test_isodom_param_odom", "odom", odometryUpdateTopicOverrides()));
}

TEST(SimpleEkfIntegrationTest, IsOdometry_ExplicitTrue_OverridesPoseStampedDefault)
{
  EXPECT_TRUE(
    resolvedIsOdometry(
      "test_isodom_param_pose_true", kDefaultUpdateTopicId,
      {std::string("simple_ekf.") + kDefaultUpdateTopicId + ".is_odometry:=true"}));
}

TEST(SimpleEkfIntegrationTest, IsOdometry_ExplicitFalse_OverridesOdometryDefault)
{
  auto overrides = odometryUpdateTopicOverrides();
  overrides.push_back("simple_ekf.odom.is_odometry:=false");
  EXPECT_FALSE(resolvedIsOdometry("test_isodom_param_odom_false", "odom", overrides));
}

// A non-bool value declares an integer parameter, so the plugin's get_parameter into a
// bool& throws. The plugin must warn and fall back to the type default rather than
// killing the node. Asserted on behaviour rather than via get_parameter: the parameter
// stays an integer on the server (its declared type cannot be changed), so only the
// resolved semantics are observable. See IsOdometry_NonBool* behaviour tests below.
TEST(SimpleEkfIntegrationTest, IsOdometry_NonBoolValue_NodeStillStarts)
{
  EXPECT_NO_THROW(
  {
    auto node = getSimpleEkfNode(
      "test_isodom_param_badval_pose",
      {std::string("simple_ekf.") + kDefaultUpdateTopicId + ".is_odometry:=1"});
    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node);
    spinSome(exec, 30);
  });
}

// ---------------------------------------------------------------------------
// reject_repeated_positions: parameter resolution
// ---------------------------------------------------------------------------

// Same shape as resolvedIsOdometry: the plugin declares the parameter on both the "user set
// it" and "use the type default" paths, so it is always readable back.
static bool resolvedRejectRepeatedPositions(
  const std::string & ns,
  const std::string & topic_id,
  const std::vector<std::string> & overrides)
{
  auto node = getSimpleEkfNode(ns, overrides);
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  spinSome(exec, 30);

  bool value = false;
  EXPECT_TRUE(
    node->get_parameter("simple_ekf." + topic_id + ".reject_repeated_positions", value))
    << "the plugin must always declare " << topic_id << ".reject_repeated_positions";
  return value;
}

TEST(SimpleEkfIntegrationTest, RejectRepeated_TypeDefault_FalseForPoseStamped)
{
  EXPECT_FALSE(
    resolvedRejectRepeatedPositions("test_reject_param_pose", kDefaultUpdateTopicId, {}));
}

TEST(SimpleEkfIntegrationTest, RejectRepeated_TypeDefault_FalseForOdometry)
{
  EXPECT_FALSE(
    resolvedRejectRepeatedPositions(
      "test_reject_param_odom", "odom", odometryUpdateTopicOverrides()));
}

TEST(SimpleEkfIntegrationTest, RejectRepeated_TypeDefault_TrueForMocap)
{
  EXPECT_TRUE(
    resolvedRejectRepeatedPositions(
      "test_reject_param_mocap", "mocap", mocapUpdateTopicOverrides()));
}

TEST(SimpleEkfIntegrationTest, RejectRepeated_ExplicitTrue_OverridesPoseStampedDefault)
{
  EXPECT_TRUE(
    resolvedRejectRepeatedPositions(
      "test_reject_param_pose_true", kDefaultUpdateTopicId,
      {std::string("simple_ekf.") + kDefaultUpdateTopicId +
        ".reject_repeated_positions:=true"}));
}

TEST(SimpleEkfIntegrationTest, RejectRepeated_ExplicitFalse_OverridesMocapDefault)
{
  auto overrides = mocapUpdateTopicOverrides();
  overrides.push_back("simple_ekf.mocap.reject_repeated_positions:=false");
  EXPECT_FALSE(
    resolvedRejectRepeatedPositions("test_reject_param_mocap_false", "mocap", overrides));
}

// ---------------------------------------------------------------------------
// reject_repeated_positions: behaviour
// ---------------------------------------------------------------------------

// Establish earth→map with *moving* poses, then publish `n_poses` poses all at the same
// position and count how many reach the EKF, observed via the plugin debug topic. Offboard
// is asserted first so the 100 Hz zero-pose correction is off and every debug message can
// only come from an accepted pose update.
//
// The establishing poses move on purpose: with rejection enabled, a retry loop republishing
// one identical pose would have its own retries dropped and could never bootstrap earth→map.
static int countAcceptedStationaryPoseUpdates(
  const std::string & ns,
  const std::vector<std::string> & overrides,
  int n_poses)
{
  auto node = getSimpleEkfNode(ns, withPlatformInfo(overrides));
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  int debug_pose_count = 0;
  auto debug_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/state_estimation/simple_ekf/pose", 10,
    [&debug_pose_count](geometry_msgs::msg::PoseStamped::SharedPtr) {debug_pose_count++;});

  auto tf_node = rclcpp::Node::make_shared(ns + "_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  exec.add_node(tf_node);
  spinSome(exec, 30);

  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.orientation.w = 1.0;

  bool tf_available = false;
  int establish_i = 0;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    pose.pose.position.x = 0.01 * (++establish_i);
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", ns + "/map", tf2::TimePointZero);
  }
  if (!tf_available) {
    return -1;
  }

  // A position no establishing pose used, so the first stationary pose is always accepted
  // and only the ones after it are repeats.
  pose.pose.position.x = 5.0;

  debug_pose_count = 0;
  for (int i = 0; i < n_poses; ++i) {
    pose.header.stamp = pub_node->now();
    pose_pub->publish(pose);
    spinSome(exec, 2);
  }
  spinSome(exec, 4);
  return debug_pose_count;
}

// Off by default for PoseStamped: a robot standing still keeps correcting the filter.
TEST(SimpleEkfIntegrationTest, RejectRepeated_Disabled_StationaryPosesStillUpdate)
{
  constexpr int kPoses = 10;
  const int accepted = countAcceptedStationaryPoseUpdates("test_reject_off", {}, kPoses);
  ASSERT_GE(accepted, 0) << "earth→map should have been established";
  EXPECT_GT(accepted, 1) << "stationary poses should keep reaching the EKF when disabled";
}

// Enabled: only the first of the identical poses gets through, the rest are dropped.
TEST(SimpleEkfIntegrationTest, RejectRepeated_Enabled_StationaryPosesDropped)
{
  constexpr int kPoses = 10;
  const int accepted = countAcceptedStationaryPoseUpdates(
    "test_reject_on",
    {std::string("simple_ekf.") + kDefaultUpdateTopicId + ".reject_repeated_positions:=true"},
    kPoses);
  ASSERT_GE(accepted, 0) << "earth→map should have been established";
  EXPECT_LE(accepted, 1) << "only the first stationary pose should reach the EKF when enabled";
}

// ---------------------------------------------------------------------------
// is_odometry: behaviour (does the correction move map→odom, or odom→base?)
// ---------------------------------------------------------------------------

struct MapToOdomProbe
{
  bool valid = false;
  double map_to_odom_x = 0.0;
  double internal_x = 0.0;
};

// Anchor earth→map at the origin, then drive the filter to x = 1.0 and report where the
// correction landed: the raw (pre-smoothing) map→odom debug topic, and the internal EKF
// pose. is_odometry=false should move map→odom; is_odometry=true should leave it at
// identity while the pose still converges (i.e. odom→base absorbed the correction).
static MapToOdomProbe probeMapToOdom(
  const std::string & ns,
  bool use_odometry_topic,
  const std::vector<std::string> & extra_overrides)
{
  MapToOdomProbe out;

  std::vector<std::string> overrides = smoothingOverrides("0.0");
  if (use_odometry_topic) {
    for (const auto & o : odometryUpdateTopicOverrides()) {
      overrides.push_back(o);
    }
  }
  for (const auto & o : extra_overrides) {
    overrides.push_back(o);
  }

  auto node = getSimpleEkfNode(ns, withPlatformInfo(overrides));
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto odom_pub = pub_node->create_publisher<nav_msgs::msg::Odometry>(
    "/" + ns + "/sensor_measurements/odom", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  geometry_msgs::msg::PoseStamped::SharedPtr map_to_odom;
  geometry_msgs::msg::PoseStamped::SharedPtr internal_pose;
  auto map_to_odom_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/debug/internal_ekf_state/map_to_odom", 10,
    [&map_to_odom](geometry_msgs::msg::PoseStamped::SharedPtr msg) {map_to_odom = msg;});
  auto internal_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/debug/internal_ekf_state/pose", 10,
    [&internal_pose](geometry_msgs::msg::PoseStamped::SharedPtr msg) {internal_pose = msg;});

  auto tf_node = rclcpp::Node::make_shared(ns + "_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  // spin_thread=false: tf_node is spun by our own executor below.
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  exec.add_node(tf_node);
  spinSome(exec, 30);

  // Go offboard first: the 100 Hz pre-offboard zero-pose correction is deliberately NOT
  // odometry, so it moves map→odom and would contaminate the observable below.
  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  // Measurements are published in the earth frame, so earth→map is set from the first one
  // (identity at the origin) and transformPoseToMapFrame takes the earth branch.
  auto publishMeasurement = [&](double x) {
      if (use_odometry_topic) {
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = "earth";
        odom.header.stamp = pub_node->now();
        odom.child_frame_id = ns + "/base_link";
        odom.pose.pose.position.x = x;
        odom.pose.pose.orientation.w = 1.0;
        odom_pub->publish(odom);
      } else {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "earth";
        pose.header.stamp = pub_node->now();
        pose.pose.position.x = x;
        pose.pose.orientation.w = 1.0;
        pose_pub->publish(pose);
      }
    };

  const std::string map_frame = ns + "/map";
  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    publishMeasurement(0.0);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform("earth", map_frame, tf2::TimePointZero);
  }
  if (!tf_available) {
    return out;
  }

  for (int i = 0; i < 40; ++i) {
    publishMeasurement(1.0);
    spinSome(exec, 1);
  }
  if (!map_to_odom || !internal_pose) {
    return out;
  }

  out.map_to_odom_x = map_to_odom->pose.position.x;
  out.internal_x = internal_pose->pose.position.x;
  out.valid = true;
  return out;
}

// A zero in a twist message is the gap the configuration fills, not an unobserved component.
TEST(SimpleEkfIntegrationTest, ZeroCovarianceTwistIsFusedWhenTheConfigurationSuppliesOne)
{
  const std::string ns = "test_twist_zero_covariance";
  std::vector<std::string> overrides = smoothingOverrides("0.0");
  for (const auto & o : std::vector<std::string>{
    "simple_ekf.update_topics:=[posestamped1, flow]",
    "simple_ekf.flow.topic:=sensor_measurements/flow/twist",
    "simple_ekf.flow.type:=geometry_msgs/msg/TwistWithCovarianceStamped",
    "simple_ekf.flow.set_earth_map:=false",
    "simple_ekf.flow.use_message_covariance:=false",
    "simple_ekf.flow.is_body_frame:=false",
    "simple_ekf.flow.linear_covariance:=[1.0e-4, 1.0e-4, 1.0e-4]"})
  {
    overrides.push_back(o);
  }

  auto node = getSimpleEkfNode(ns, withPlatformInfo(overrides));
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto twist_pub = pub_node->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
    "/" + ns + "/sensor_measurements/flow/twist", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  geometry_msgs::msg::TwistStamped::SharedPtr internal_twist;
  auto twist_sub = sub_node->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/" + ns + "/debug/internal_ekf_state/twist", 10,
    [&internal_twist](geometry_msgs::msg::TwistStamped::SharedPtr msg) {internal_twist = msg;});

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  spinSome(exec, 30);

  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  // Anchors earth->map, which a velocity cannot do on its own.
  for (int i = 0; i < 10; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "earth";
    pose.header.stamp = pub_node->now();
    pose.pose.orientation.w = 1.0;
    pose_pub->publish(pose);
    spinSome(exec, 1);
  }

  for (int i = 0; i < 40; ++i) {
    geometry_msgs::msg::TwistWithCovarianceStamped twist;
    twist.header.frame_id = ns + "/map";
    twist.header.stamp = pub_node->now();
    twist.twist.twist.linear.x = 1.0;
    twist.twist.covariance.fill(0.0);
    twist_pub->publish(twist);
    spinSome(exec, 1);
  }

  ASSERT_NE(internal_twist, nullptr) << "the internal twist was never published";
  EXPECT_GT(internal_twist->twist.linear.x, 0.5)
    << "the configured covariance should have been used instead of dropping the measurement";
}

TEST(SimpleEkfIntegrationTest, IsOdometry_False_MovesMapToOdom)
{
  auto p = probeMapToOdom("test_isodom_behav_false", false, {});
  ASSERT_TRUE(p.valid) << "probe did not reach a usable state";
  EXPECT_GT(p.internal_x, 0.5) << "the filter should have converged on the measurement";
  EXPECT_GT(std::abs(p.map_to_odom_x), 0.1)
    << "a non-odometry correction should move map→odom";
}

TEST(SimpleEkfIntegrationTest, IsOdometry_ExplicitTrue_KeepsMapToOdomFixed)
{
  auto p = probeMapToOdom(
    "test_isodom_behav_true", false,
    {std::string("simple_ekf.") + kDefaultUpdateTopicId + ".is_odometry:=true"});
  ASSERT_TRUE(p.valid) << "probe did not reach a usable state";
  // The convergence check matters: without it, "map→odom stayed at identity" would also
  // pass if nothing had happened at all.
  EXPECT_GT(p.internal_x, 0.5) << "the filter should have converged on the measurement";
  // Exact, not approximate: update_pose_odom never writes map_to_odom.
  EXPECT_NEAR(p.map_to_odom_x, 0.0, 1e-9)
    << "an odometry correction should leave map→odom untouched";
}

TEST(SimpleEkfIntegrationTest, IsOdometry_TypeDefault_OdometryKeepsMapToOdomFixed)
{
  // No is_odometry override: proves the nav_msgs/msg/Odometry default reaches the EKF,
  // not just the parameter server.
  auto p = probeMapToOdom("test_isodom_behav_odomdefault", true, {});
  ASSERT_TRUE(p.valid) << "probe did not reach a usable state";
  EXPECT_GT(p.internal_x, 0.5) << "the filter should have converged on the measurement";
  EXPECT_NEAR(p.map_to_odom_x, 0.0, 1e-9)
    << "an odometry-typed topic should leave map→odom untouched by default";
}

// A non-bool is_odometry must fall back to the *topic's own type default*, not to a
// hardcoded false. Checked on both sides so a constant fallback would fail one of them.
TEST(SimpleEkfIntegrationTest, IsOdometry_NonBoolValue_FallsBackToPoseStampedDefault)
{
  auto p = probeMapToOdom(
    "test_isodom_behav_badval_pose", false,
    {std::string("simple_ekf.") + kDefaultUpdateTopicId + ".is_odometry:=1"});
  ASSERT_TRUE(p.valid) << "probe did not reach a usable state";
  EXPECT_GT(p.internal_x, 0.5) << "the filter should have converged on the measurement";
  EXPECT_GT(std::abs(p.map_to_odom_x), 0.1)
    << "fallback for a PoseStamped topic should be is_odometry=false";
}

TEST(SimpleEkfIntegrationTest, IsOdometry_NonBoolValue_FallsBackToOdometryDefault)
{
  auto p = probeMapToOdom(
    "test_isodom_behav_badval_odom", true, {"simple_ekf.odom.is_odometry:=1"});
  ASSERT_TRUE(p.valid) << "probe did not reach a usable state";
  EXPECT_GT(p.internal_x, 0.5) << "the filter should have converged on the measurement";
  EXPECT_NEAR(p.map_to_odom_x, 0.0, 1e-9)
    << "fallback for a nav_msgs/msg/Odometry topic should be is_odometry=true";
}

// The published angular velocity is the gyro of the IMU message just processed, not the one
// before it.
TEST(SimpleEkfIntegrationTest, PublishedAngularVelocityIsTheLatestImuSample)
{
  const std::string ns = "test_twist_latest_imu";
  auto node = getSimpleEkfNode(
    ns, withPlatformInfo({"simple_ekf.internal_ekf_debug_topics:=debug/internal_ekf_state"}));
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto imu_pub = pub_node->create_publisher<sensor_msgs::msg::Imu>(
    "/" + ns + "/sensor_measurements/imu", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  geometry_msgs::msg::TwistStamped::SharedPtr internal_twist;
  auto twist_sub = sub_node->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/" + ns + "/debug/internal_ekf_state/twist", 10,
    [&internal_twist](geometry_msgs::msg::TwistStamped::SharedPtr msg) {internal_twist = msg;});

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  spinSome(exec, 30);

  // Offboard stops the pre-flight zero-pose timer, which would republish the twist on its own.
  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  // Anchors earth->map, without which IMU messages are ignored.
  for (int i = 0; i < 10; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "earth";
    pose.header.stamp = pub_node->now();
    pose.pose.orientation.w = 1.0;
    pose_pub->publish(pose);
    spinSome(exec, 1);
  }

  sensor_msgs::msg::Imu imu;
  imu.linear_acceleration.z = 9.81;
  imu.orientation_covariance[0] = -1.0;
  auto publishImu = [&](double yaw_rate) {
      imu.header.stamp = pub_node->now();
      imu.angular_velocity.z = yaw_rate;
      imu_pub->publish(imu);
      spinSome(exec, 1);
    };
  for (int i = 0; i < 10; ++i) {
    publishImu(0.5);
  }
  publishImu(2.0);
  spinSome(exec, 3);

  ASSERT_NE(internal_twist, nullptr) << "the internal twist was never published";
  EXPECT_NEAR(internal_twist->twist.angular.z, 2.0, 1e-3)
    << "the twist should carry the IMU sample just processed, not the previous one";
}

// Until the plugin has set every link of the tree, self_localization would compose identity
// stand-ins into a pose at the earth origin, so it stays silent, also from the rate timer.
TEST(SimpleEkfIntegrationTest, SelfLocalizationWaitsForTheFullTree)
{
  const std::string ns = "test_selfloc_waits_for_tree";
  auto node = getSimpleEkfNode(ns, {"publish_hz:=50.0"});
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto imu_pub = pub_node->create_publisher<sensor_msgs::msg::Imu>(
    "/" + ns + "/sensor_measurements/imu", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  int pose_count = 0;
  auto pose_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/self_localization/pose", 10,
    [&pose_count](geometry_msgs::msg::PoseStamped::SharedPtr) {++pose_count;});

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  // Past the 1 s deferred setup(), leaving the 50 Hz publish timer a second to run.
  spinSome(exec, 40);

  EXPECT_EQ(pose_count, 0) << "self_localization was published before the tree was set";

  sensor_msgs::msg::Imu imu;
  imu.linear_acceleration.z = 9.81;
  imu.orientation_covariance[0] = -1.0;
  for (int i = 0; i < 20 && pose_count == 0; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "earth";
    pose.header.stamp = pub_node->now();
    pose.pose.orientation.w = 1.0;
    pose_pub->publish(pose);
    imu.header.stamp = pub_node->now();
    imu_pub->publish(imu);
    spinSome(exec, 2);
  }

  EXPECT_GT(pose_count, 0) << "self_localization should be published once the tree is set";
}

// map->odom carries every EKF correction, so it is a dynamic link. Sent once as static, the
// identity is latched and republished with earth->map, and a TF buffer returns it instead of
// the live value.
TEST(SimpleEkfIntegrationTest, MapToOdomIsNeverStatic)
{
  const std::string ns = "test_map_odom_not_static";
  auto node = getSimpleEkfNode(ns);
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto imu_pub = pub_node->create_publisher<sensor_msgs::msg::Imu>(
    "/" + ns + "/sensor_measurements/imu", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  bool static_earth_to_map = false;
  bool static_map_to_odom = false;
  auto static_sub = sub_node->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", tf2_ros::StaticListenerQoS(),
    [&](tf2_msgs::msg::TFMessage::SharedPtr msg) {
      for (const auto & transform : msg->transforms) {
        static_earth_to_map |= transform.child_frame_id == ns + "/map";
        static_map_to_odom |= transform.child_frame_id == ns + "/odom";
      }
    });

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  spinSome(exec, 30);

  sensor_msgs::msg::Imu imu;
  imu.linear_acceleration.z = 9.81;
  imu.orientation_covariance[0] = -1.0;
  for (int i = 0; i < 20; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "earth";
    pose.header.stamp = pub_node->now();
    pose.pose.orientation.w = 1.0;
    pose_pub->publish(pose);
    imu.header.stamp = pub_node->now();
    imu_pub->publish(imu);
    spinSome(exec, 1);
  }
  spinSome(exec, 5);

  // The default config publishes earth->map as static, which shows the subscription works.
  ASSERT_TRUE(static_earth_to_map) << "earth->map never reached /tf_static";
  EXPECT_FALSE(static_map_to_odom) << "map->odom was published on /tf_static";
}

// ---------------------------------------------------------------------------
// Frame ids
// ---------------------------------------------------------------------------

// Set earth→map from poses stamped first_frame at first_x, fuse 40 poses stamped frame at x,
// and return where the vehicle is along x in the earth frame, before smoothing. NaN if the
// filter never got that far.
static double earthXAfterPoses(
  const std::string & ns, const std::vector<std::string> & extra_overrides,
  const std::string & earth_frame, const std::string & first_frame, double first_x,
  const std::string & frame, double x)
{
  std::vector<std::string> overrides = smoothingOverrides("1.0");
  for (const auto & o : extra_overrides) {
    overrides.push_back(o);
  }

  auto node = getSimpleEkfNode(ns, withPlatformInfo(overrides));
  auto pub_node = rclcpp::Node::make_shared(ns + "_pub");
  auto pose_pub = pub_node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/ground_truth/pose", rclcpp::SensorDataQoS());
  auto info_pub = pub_node->create_publisher<as2_msgs::msg::PlatformInfo>(
    "/" + ns + "/platform/info", rclcpp::SensorDataQoS());

  auto sub_node = rclcpp::Node::make_shared(ns + "_sub");
  geometry_msgs::msg::PoseStamped::SharedPtr internal_pose;
  auto internal_sub = sub_node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/" + ns + "/debug/internal_ekf_state/pose", 10,
    [&internal_pose](geometry_msgs::msg::PoseStamped::SharedPtr msg) {internal_pose = msg;});

  auto tf_node = rclcpp::Node::make_shared(ns + "_tf_listener");
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(tf_node->get_clock());
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, tf_node, false);

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(pub_node);
  exec.add_node(sub_node);
  exec.add_node(tf_node);
  spinSome(exec, 30);

  // Offboard, so that the pre-flight correction does not pull the state as well
  as2_msgs::msg::PlatformInfo info;
  info.offboard = true;
  for (int i = 0; i < 5; ++i) {
    info_pub->publish(info);
    spinSome(exec, 2);
  }

  auto publishPose = [&](const std::string & frame_id, double position_x) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = frame_id;
      pose.header.stamp = pub_node->now();
      pose.pose.position.x = position_x;
      pose.pose.orientation.w = 1.0;
      pose_pub->publish(pose);
    };

  bool tf_available = false;
  auto deadline = pub_node->now() + rclcpp::Duration(2, 0);
  while (!tf_available && pub_node->now() < deadline) {
    publishPose(first_frame, first_x);
    spinSome(exec, 5);
    tf_available = tf_buffer->canTransform(earth_frame, ns + "/map", tf2::TimePointZero);
  }
  if (!tf_available) {
    return std::nan("");
  }

  for (int i = 0; i < 40; ++i) {
    publishPose(frame, x);
    spinSome(exec, 1);
  }
  if (!internal_pose || internal_pose->header.frame_id != earth_frame) {
    return std::nan("");
  }
  return internal_pose->pose.position.x;
}

// With the earth frame renamed, a pose stamped with the new name is an earth frame pose when
// it sets earth→map and when it is fused afterwards alike. Resolved by a substring that
// looked for "earth", the fused ones were taken as map frame poses, and the earth offset was
// counted twice.
TEST(SimpleEkfIntegrationTest, RenamedEarthFrame_FusedPosesStayInTheEarthFrame)
{
  const double x = earthXAfterPoses(
    "test_renamed_earth", {"earth_frame_id:=/world"}, "world", "world", 5.0, "world", 5.0);
  ASSERT_FALSE(std::isnan(x)) << "the filter never set world→map and fused the poses";
  EXPECT_NEAR(x, 5.0, 0.05) << "the drone should stay where the poses put it, not twice as far";
}

// A frame id that is none of the estimator's is still fused, with the frame guessed from its
// name as before: "map" without the namespace is taken as the map frame.
TEST(SimpleEkfIntegrationTest, UnknownFrameId_IsGuessedFromItsName)
{
  const double x = earthXAfterPoses(
    "test_guessed_frame", {}, "earth", "earth", 0.0, "map", 1.0);
  ASSERT_FALSE(std::isnan(x)) << "the filter never set earth→map and fused the poses";
  EXPECT_NEAR(x, 1.0, 0.05) << "a pose stamped 'map' should have been fused as a map pose";
}

// ---------------------------------------------------------------------------
// IMU model fallback and the fused_pose / checks debug topics
//
// The node starts from a first pose (earth→map), gets IMU readings at rest, and then the IMU
// stops while commands keep arriving: zero body rates and a thrust of two vehicle weights,
// so a filter predicting with them climbs at 1 g. Without the IMU model fallback nothing predicts
// and the state stays where the IMU left it. platform_topic is empty so the pre-flight
// correction does not hold the drone at the origin.
// ---------------------------------------------------------------------------

namespace
{

constexpr int kChecksSize = 6;
constexpr int kImuReceived = 3;
constexpr int kUsingImuModelFallback = 5;

struct ImuModelFallbackHarness
{
  std::string ns;
  std::shared_ptr<as2_state_estimator::StateEstimator> node;
  rclcpp::Node::SharedPtr io_node;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr rates_pub;
  rclcpp::Publisher<as2_msgs::msg::Thrust>::SharedPtr thrust_pub;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr internal_pose_sub;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr fused_pose_sub;
  rclcpp::Subscription<as2_msgs::msg::UInt16MultiArrayStamped>::SharedPtr checks_sub;
  rclcpp::executors::MultiThreadedExecutor exec;

  std::optional<geometry_msgs::msg::PoseStamped> internal_pose;
  std::optional<geometry_msgs::msg::PoseStamped> fused_pose;
  std::optional<as2_msgs::msg::UInt16MultiArrayStamped> checks;

  ImuModelFallbackHarness(const std::string & name, bool imu_model_fallback)
  : ns(name)
  {
    std::vector<std::string> overrides = {
      "simple_ekf.internal_ekf_debug_topics:=debug/ekf",
      "simple_ekf.platform_topic:=''",
    };
    if (imu_model_fallback) {
      overrides.push_back("simple_ekf.imu_model_fallback.body_rates_topic:=actuator_command/twist");
      overrides.push_back("simple_ekf.imu_model_fallback.thrust_topic:=actuator_command/thrust");
      overrides.push_back("simple_ekf.imu_model_fallback.mass:=1.0");
      overrides.push_back("simple_ekf.imu_model_fallback.imu_timeout_ms:=20.0");
    }
    node = getSimpleEkfNode(ns, overrides);

    io_node = rclcpp::Node::make_shared(ns + "_io");
    const auto qos = rclcpp::SensorDataQoS();
    pose_pub = io_node->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/" + ns + "/ground_truth/pose", qos);
    imu_pub = io_node->create_publisher<sensor_msgs::msg::Imu>(
      "/" + ns + "/sensor_measurements/imu", qos);
    rates_pub = io_node->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/" + ns + "/actuator_command/twist", qos);
    thrust_pub = io_node->create_publisher<as2_msgs::msg::Thrust>(
      "/" + ns + "/actuator_command/thrust", qos);
    internal_pose_sub = io_node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/" + ns + "/debug/ekf/pose", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {internal_pose = *msg;});
    fused_pose_sub = io_node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/" + ns + "/debug/ekf/fused_pose", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {fused_pose = *msg;});
    checks_sub = io_node->create_subscription<as2_msgs::msg::UInt16MultiArrayStamped>(
      "/" + ns + "/debug/ekf/checks", 10,
      [this](as2_msgs::msg::UInt16MultiArrayStamped::SharedPtr msg) {checks = *msg;});

    exec.add_node(node);
    exec.add_node(io_node);
    // The StateEstimator's 1 s deferred setup() creates the plugin's subscriptions
    spinSome(exec, 30);
  }

  // Spin for `duration`, calling `publish` about every 5 ms
  void runFor(std::chrono::milliseconds duration, const std::function<void()> & publish)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      publish();
      exec.spin_some(2ms);
      std::this_thread::sleep_for(5ms);
    }
  }

  void publishPose(double z)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = io_node->now();
    pose.header.frame_id = "earth";
    pose.pose.position.z = z;
    pose.pose.orientation.w = 1.0;
    pose_pub->publish(pose);
  }

  void publishImuAtRest()
  {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = io_node->now();
    imu.header.frame_id = ns + "/base_link";
    imu.linear_acceleration.z = 9.81;
    imu.orientation.w = 1.0;
    imu_pub->publish(imu);
  }

  // Zero body rates and a thrust of two weights (mass 1 kg): 1 g of net upwards acceleration
  void publishClimbCommands()
  {
    as2_msgs::msg::Thrust thrust;
    thrust.header.stamp = io_node->now();
    thrust.thrust = 2.0 * 9.81;
    thrust_pub->publish(thrust);
    geometry_msgs::msg::TwistStamped rates;
    rates.header.stamp = io_node->now();
    rates.header.frame_id = ns + "/base_link";
    rates_pub->publish(rates);
  }

  // Earth→map from a first pose, then the IMU at rest alongside the pose for a while
  void startAtRest()
  {
    runFor(500ms, [this]() {publishPose(0.0);});
    runFor(500ms, [this]() {publishPose(0.0); publishImuAtRest();});
  }

  double internalZ() const
  {
    return internal_pose ? internal_pose->pose.position.z : std::nan("");
  }
};

}  // namespace

TEST(SimpleEkfIntegrationTest, ImuModelFallback_DisabledByDefault_StateFreezesWithoutImu)
{
  ImuModelFallbackHarness h("test_imu_model_fallback_off", false);
  EXPECT_EQ(h.node->count_subscribers("/test_imu_model_fallback_off/actuator_command/twist"), 0u);

  h.startAtRest();
  h.runFor(500ms, [&h]() {h.publishClimbCommands();});

  ASSERT_TRUE(h.checks.has_value());
  EXPECT_EQ(h.checks->data[kUsingImuModelFallback], 0u);
  EXPECT_NEAR(h.internalZ(), 0.0, 0.05) << "without the IMU model fallback nothing predicts";
}

TEST(SimpleEkfIntegrationTest, ImuModelFallback_TakesOverAfterTimeout)
{
  ImuModelFallbackHarness h("test_imu_model_fallback_on", true);
  h.startAtRest();
  ASSERT_TRUE(h.checks.has_value());
  EXPECT_EQ(h.checks->data[kUsingImuModelFallback], 0u) << "the IMU is still arriving";

  // 0.5 s at 1 g is about 1.2 m. Only the commands can have moved the state up
  h.runFor(500ms, [&h]() {h.publishClimbCommands();});

  EXPECT_EQ(h.checks->data[kUsingImuModelFallback], 1u);
  EXPECT_GT(h.internalZ(), 0.3) << "the commanded thrust should have been integrated";
}

TEST(SimpleEkfIntegrationTest, ImuModelFallback_RealImuResumes_ClearsFlag)
{
  ImuModelFallbackHarness h("test_imu_model_fallback_back", true);
  h.startAtRest();
  h.runFor(300ms, [&h]() {h.publishClimbCommands();});
  ASSERT_EQ(h.checks->data[kUsingImuModelFallback], 1u);

  h.runFor(300ms, [&h]() {h.publishClimbCommands(); h.publishImuAtRest();});
  EXPECT_EQ(h.checks->data[kUsingImuModelFallback], 0u) << "the real IMU should take over again";
}

TEST(SimpleEkfIntegrationTest, Checks_ReportsFlagsWithLabels)
{
  ImuModelFallbackHarness h("test_checks", false);
  // Before any pose or IMU the timer does not run the filter, but it publishes the checks
  h.runFor(200ms, []() {});
  ASSERT_TRUE(h.checks.has_value());
  ASSERT_EQ(h.checks->data.size(), static_cast<std::size_t>(kChecksSize));
  ASSERT_EQ(h.checks->layout.dim.size(), 1u);
  EXPECT_EQ(
    h.checks->layout.dim[0].label,
    "earth_map_set,map_odom_set,odom_base_set,imu_received,flight_started,"
    "using_imu_model_fallback");
  EXPECT_EQ(h.checks->layout.dim[0].size, static_cast<uint32_t>(kChecksSize));
  EXPECT_EQ(h.checks->data[0], 0u);
  EXPECT_EQ(h.checks->data[kImuReceived], 0u);

  h.startAtRest();
  // platform_topic is empty: offboard is assumed, so the flight has started
  for (int i = 0; i < kChecksSize; ++i) {
    const uint16_t expected = i == kUsingImuModelFallback ? 0 : 1;
    EXPECT_EQ(h.checks->data[i], expected) << "flag " << i;
  }
}

TEST(SimpleEkfIntegrationTest, FusedPose_PublishedInMapFrameAfterUpdate)
{
  ImuModelFallbackHarness h("test_fused_pose", false);
  h.startAtRest();
  h.fused_pose.reset();

  // earth→map is the identity here (first pose at the origin), so the map pose is the pose
  h.runFor(300ms, [&h]() {h.publishPose(0.2); h.publishImuAtRest();});

  ASSERT_TRUE(h.fused_pose.has_value()) << "a fused pose should be published after an update";
  EXPECT_EQ(h.fused_pose->header.frame_id, "test_fused_pose/map");
  EXPECT_NEAR(h.fused_pose->pose.position.z, 0.2, 1e-6);
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  auto result = RUN_ALL_TESTS();
  // Explicitly release the last StateEstimator node (and its pluginlib ClassLoader) here,
  // while the process is still in a normal state. Left to the static destructor at program
  // exit, unloading the plugin's shared library races with the dynamic linker's own global
  // teardown and reliably segfaults inside class_loader.
  as2_state_estimator::StateEstimator::instance_.reset();
  rclcpp::shutdown();
  return result;
}
