// Copyright (c) 2026 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_transport_imu_type/imu.hpp"

#include <future>

#include "gtest/gtest.h"

using Imu = qrb_ros::transport::type::Imu;
using Adapter = rclcpp::TypeAdapter<Imu, sensor_msgs::msg::Imu>;

sensor_msgs::msg::Imu sample_imu()
{
  sensor_msgs::msg::Imu msg;
  msg.header.frame_id = "imu_link";
  msg.header.stamp.sec = 123;
  msg.header.stamp.nanosec = 456;
  msg.linear_acceleration.x = 1.25;
  msg.linear_acceleration.y = -2.5;
  msg.linear_acceleration.z = 9.75;
  msg.angular_velocity.x = -0.125;
  msg.angular_velocity.y = 0.25;
  msg.angular_velocity.z = 0.5;
  return msg;
}

void expect_sample(const sensor_msgs::msg::Imu & actual)
{
  const auto expected = sample_imu();
  EXPECT_EQ(actual.header, expected.header);
  EXPECT_EQ(actual.linear_acceleration, expected.linear_acceleration);
  EXPECT_EQ(actual.angular_velocity, expected.angular_velocity);
}

TEST(ImuAdapter, PreservesHeaderAndAllSensorAxes)
{
  Imu custom;
  Adapter::convert_to_custom(sample_imu(), custom);
  ASSERT_NE(custom.acceleration, nullptr);
  ASSERT_NE(custom.gyro, nullptr);
  sensor_msgs::msg::Imu result;
  Adapter::convert_to_ros_message(custom, result);
  expect_sample(result);
}

TEST(ImuAdapter, MissingSensorDataDoesNotDereferenceNull)
{
  Imu custom;
  sensor_msgs::msg::Imu result;
  Adapter::convert_to_ros_message(custom, result);
  EXPECT_EQ(result.linear_acceleration.x, 0.0);
  custom.acceleration = std::make_shared<sensors_event_t>();
  Adapter::convert_to_ros_message(custom, result);
  EXPECT_EQ(result.angular_velocity.x, 0.0);
}

TEST(ImuTransport, DeliversIntraProcessMessageWithinDeadline)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context).use_intra_process_comms(true);
  auto node = std::make_shared<rclcpp::Node>("imu_roundtrip_test", options);
  std::promise<Imu> received;
  auto future = received.get_future();
  auto sub = node->create_subscription<Imu>("imu_roundtrip", 10,
      [&received](const std::shared_ptr<const Imu> msg) { received.set_value(*msg); });
  auto pub = node->create_publisher<Imu>("imu_roundtrip", 10);
  auto msg = std::make_unique<Imu>();
  Adapter::convert_to_custom(sample_imu(), *msg);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  pub->publish(std::move(msg));
  const auto status = executor.spin_until_future_complete(future, std::chrono::seconds(5));
  EXPECT_EQ(status, rclcpp::FutureReturnCode::SUCCESS);
  if (status == rclcpp::FutureReturnCode::SUCCESS) {
    sensor_msgs::msg::Imu result;
    Adapter::convert_to_ros_message(future.get(), result);
    expect_sample(result);
  }
  executor.remove_node(node);
  context->shutdown("test complete");
}
