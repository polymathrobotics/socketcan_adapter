// Copyright (c) 2025-present Polymath Robotics, Inc. All rights reserved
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

#ifndef SOCKETCAN_ADAPTER__CAN_TRANSPORT_HPP_
#define SOCKETCAN_ADAPTER__CAN_TRANSPORT_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "socketcan_adapter/can_frame.hpp"

namespace polymath::socketcan
{

constexpr std::chrono::duration<float> JOIN_RECEPTION_TIMEOUT_S = std::chrono::duration<float>(0.1);

/// @class polymath::socketcan::CanTransport
/// @brief Minimal interface to a CAN bus: open, send, and receive through a callback.
/// Code that talks to CAN depends on this class, so a test can supply InMemoryCanTransport
/// where production code supplies SocketcanAdapter.
class CanTransport
{
public:
  using socket_error_string_t = std::string;

  virtual ~CanTransport() = default;

  /// @brief Open the transport
  /// @return bool successfully opened
  virtual bool openSocket() = 0;

  /// @brief Close the transport
  /// @return bool successfully closed
  virtual bool closeSocket() = 0;

  /// @brief Set the function called for each received frame, on the reception thread
  /// @param callback_function INPUT To be called on receipt of a can frame
  /// @return success on receive callback set
  virtual bool setOnReceiveCallback(
    std::function<void(std::unique_ptr<const CanFrame> frame)> && callback_function) = 0;

  /// @brief Start a reception thread (calls callback)
  /// @return success on started
  virtual bool startReceptionThread() = 0;

  /// @brief Stop and join reception thread
  /// @param timeout_s INPUT timeout in seconds, <=0 means no timeout
  /// @return success on closed and joined thread
  virtual bool joinReceptionThread(const std::chrono::duration<float> & timeout_s = JOIN_RECEPTION_TIMEOUT_S) = 0;

  /// @brief Transmit a can frame
  /// @param frame INPUT const reference to the frame
  /// @return optional error string filled with an error message if any
  virtual std::optional<socket_error_string_t> send(const CanFrame & frame) = 0;
};

}  // namespace polymath::socketcan

#endif  // SOCKETCAN_ADAPTER__CAN_TRANSPORT_HPP_
