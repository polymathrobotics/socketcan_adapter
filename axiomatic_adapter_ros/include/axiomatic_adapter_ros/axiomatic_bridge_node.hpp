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

#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "axiomatic_adapter/axiomatic_socketcan_bridge.hpp"
#include "axiomatic_adapter_ros/axiomatic_bridge_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

namespace polymath::can
{

/// @class polymath::can::AxiomaticBridgeNode
/// @brief Lifecycle node around AxiomaticSocketcanBridge: bridges the converter's CAN frames to a SocketCAN interface
/// and publishes the raw (serial) data the converter forwards on `raw_data`, for models that forward serial data.
///
/// Its parameters, all read when the node configures, are in `src/axiomatic_bridge_parameters.yaml`.
class AxiomaticBridgeNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit AxiomaticBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// @brief Destroys the bridge, which joins its reception threads, before the publisher they use
  ~AxiomaticBridgeNode() override = default;

  /// @brief Opens the SocketCAN interface and connects to the converter
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /// @brief Starts the reception threads
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /// @brief Joins the reception threads
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /// @brief Closes the sockets
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /// @brief Closes the sockets
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  /// Runs on the converter's reception thread
  void publishRawData(std::vector<uint8_t> data);

  axiomatic_bridge::ParamListener param_listener_;

  // Declared in the order they are created; destroyed in reverse, so the bridge's threads stop before the publisher goes
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::UInt8MultiArray>::SharedPtr raw_data_publisher_;
  std::unique_ptr<AxiomaticSocketcanBridge> bridge_;
};

}  // namespace polymath::can
