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
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "axiomatic_adapter/axiomatic_model.hpp"

namespace polymath::can
{

AxiomaticBridgeNode::AxiomaticBridgeNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("axiomatic_bridge", "", options)
, param_listener_(get_node_parameters_interface())
{}

AxiomaticBridgeNode::CallbackReturn AxiomaticBridgeNode::on_configure(const rclcpp_lifecycle::State & state)
{
  const axiomatic_bridge::Params params = param_listener_.get_params();

  std::unique_ptr<const AxiomaticModel> model = makeModel(params.model);
  std::function<void(std::vector<uint8_t> data)> raw_data_callback = [](std::vector<uint8_t> /*data*/) {};
  if (model->supportsRawData()) {
    raw_data_publisher_ = create_publisher<std_msgs::msg::UInt8MultiArray>("raw_data", rclcpp::QoS(100).reliable());
    raw_data_callback = [this](std::vector<uint8_t> data) { publishRawData(std::move(data)); };
  } else {
    RCLCPP_WARN(
      get_logger(), "Model %s does not forward serial data, so raw_data is not published", params.model.c_str());
  }

  bridge_ = std::make_unique<AxiomaticSocketcanBridge>(
    params.can_interface,
    params.ip_address,
    std::to_string(params.port),
    false,
    params.tcp_nodelay,
    std::move(model),
    std::move(raw_data_callback));

  if (!bridge_->on_configure()) {
    RCLCPP_ERROR(
      get_logger(),
      "Could not open %s or connect to %s:%ld",
      params.can_interface.c_str(),
      params.ip_address.c_str(),
      params.port);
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
