// Copyright (c) 2026-present Polymath Robotics, Inc. All rights reserved
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "axiomatic_adapter_ros/axiomatic_bridge_node.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "axiomatic_adapter/axiomatic_model.hpp"

namespace polymath::can
{

AxiomaticBridgeNode::AxiomaticBridgeNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("axiomatic_bridge", "", options)
{
  declare_parameter("can_interface", std::string("vcan0"));
  declare_parameter("ip_address", std::string("192.168.0.34"));
  declare_parameter("port", 4000);
  declare_parameter("model", std::string("ax140900"));
  declare_parameter("tcp_nodelay", true);
}

AxiomaticBridgeNode::CallbackReturn AxiomaticBridgeNode::on_configure(const rclcpp_lifecycle::State & state)
{
  const std::string can_interface = get_parameter("can_interface").as_string();
  const std::string ip_address = get_parameter("ip_address").as_string();
  const int64_t port = get_parameter("port").as_int();
  const std::string model = get_parameter("model").as_string();

  std::unique_ptr<const AxiomaticModel> axiomatic_model;
  try {
    axiomatic_model = makeModel(model);
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "%s", error.what());
    return CallbackReturn::FAILURE;
  }

  raw_data_publisher_ = create_publisher<std_msgs::msg::UInt8MultiArray>("raw_data", rclcpp::QoS(100).reliable());
  bridge_ = std::make_unique<AxiomaticSocketcanBridge>(
    can_interface,
    ip_address,
    std::to_string(port),
    false,
    get_parameter("tcp_nodelay").as_bool(),
    std::move(axiomatic_model),
    [this](std::vector<uint8_t> data) { publishRawData(std::move(data)); });

  if (!bridge_->on_configure()) {
    RCLCPP_ERROR(
      get_logger(), "Could not open %s or connect to %s:%ld", can_interface.c_str(), ip_address.c_str(), port);
    bridge_.reset();
    raw_data_publisher_.reset();
    return CallbackReturn::FAILURE;
  }
  return LifecycleNode::on_configure(state);
}

AxiomaticBridgeNode::CallbackReturn AxiomaticBridgeNode::on_activate(const rclcpp_lifecycle::State & state)
{
  if (!bridge_->on_activate()) {
    RCLCPP_ERROR(get_logger(), "Could not start the reception threads");
    return CallbackReturn::FAILURE;
  }
  return LifecycleNode::on_activate(state);
}

AxiomaticBridgeNode::CallbackReturn AxiomaticBridgeNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  if (!bridge_->on_deactivate()) {
    RCLCPP_ERROR(get_logger(), "The reception threads did not stop in time");
    return CallbackReturn::FAILURE;
  }
  return LifecycleNode::on_deactivate(state);
}

AxiomaticBridgeNode::CallbackReturn AxiomaticBridgeNode::on_cleanup(const rclcpp_lifecycle::State & state)
{
  bridge_.reset();
  raw_data_publisher_.reset();
  return LifecycleNode::on_cleanup(state);
}

AxiomaticBridgeNode::CallbackReturn AxiomaticBridgeNode::on_shutdown(const rclcpp_lifecycle::State & state)
{
  bridge_.reset();
  raw_data_publisher_.reset();
  return LifecycleNode::on_shutdown(state);
}

void AxiomaticBridgeNode::publishRawData(std::vector<uint8_t> data)
{
  std_msgs::msg::UInt8MultiArray message;
  message.data = std::move(data);
  raw_data_publisher_->publish(message);
}

}  // namespace polymath::can
