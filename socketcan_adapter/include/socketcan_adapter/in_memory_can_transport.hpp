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

#ifndef SOCKETCAN_ADAPTER__IN_MEMORY_CAN_TRANSPORT_HPP_
#define SOCKETCAN_ADAPTER__IN_MEMORY_CAN_TRANSPORT_HPP_

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "socketcan_adapter/can_frame.hpp"
#include "socketcan_adapter/can_transport.hpp"

namespace polymath::socketcan
{

/// @class polymath::socketcan::InMemoryCanTransport
/// @brief A CanTransport with no socket, for tests that run without a CAN interface.
///
/// Frames given to inject() are delivered to the receive callback on the transport's own reception thread,
/// in injection order.
/// The receive callback is never called from inside send() or inject(),
/// so a caller may hold a lock across either call while the callback takes the same lock.
/// Sent frames go to the on-send hook on the caller's thread and are not delivered to the receive callback.
/// All methods are thread safe.
/// The receive callback and the on-send hook run without the transport's lock held, so they may call inject().
///
/// | Call                     | Closed                  | Open, not receiving                      | Open, receiving                 |
/// | ------------------------ | ----------------------- | ---------------------------------------- | ------------------------------- |
/// | openSocket()             | opens, true             | true                                     | true                            |
/// | closeSocket()            | false                   | closes, drops queued frames, true        | same, thread stays until joined |
/// | startReceptionThread()   | false                   | starts, delivers queued frames, true     | false                           |
/// | joinReceptionThread(t)   | false unless thread runs| false                                    | stops, true if joined within t  |
/// | inject(frame)            | dropped, false          | queued, true                             | queued, delivered in order, true|
/// | send(frame)              | error string            | hook on caller's thread, nullopt         | same                            |
class InMemoryCanTransport : public CanTransport
{
public:
  using receive_callback_t = std::function<void(std::unique_ptr<const CanFrame> frame)>;
  using send_callback_t = std::function<void(const CanFrame & frame)>;

  InMemoryCanTransport() = default;

  /// @brief Stops and joins the reception thread
  ~InMemoryCanTransport() override;

  InMemoryCanTransport(const InMemoryCanTransport &) = delete;
  InMemoryCanTransport & operator=(const InMemoryCanTransport &) = delete;

  /// @brief Open the transport, which can be opened again after a close
  /// @return true
  bool openSocket() override;

  /// @brief Close the transport and drop queued frames. A running reception thread stays until joined.
  /// @return false if already closed
  bool closeSocket() override;

  /// @brief Set the function called for each injected frame, on the reception thread
  /// @return true
  bool setOnReceiveCallback(std::function<void(std::unique_ptr<const CanFrame> frame)> && callback_function) override;

  /// @brief Start the reception thread, which delivers queued frames
  /// @return false if closed or already receiving
  bool startReceptionThread() override;

  /// @brief Stop the reception thread and join it
  /// @param timeout_s INPUT timeout in seconds, <=0 means no timeout
  /// @return true if the thread was joined within the timeout, false if none runs or it did not stop in time.
  /// A callback that does not return keeps the thread running, and a later call can join it.
  /// When calls race, one joins the thread and returns true and the others return false.
  /// Do not call it from the receive callback, which would wait for itself.
  bool joinReceptionThread(const std::chrono::duration<float> & timeout_s = JOIN_RECEPTION_TIMEOUT_S) override;

  /// @brief Pass a frame to the on-send hook, on the calling thread
  /// @param frame INPUT frame to send
  /// @return an error string if the transport is closed, nullopt otherwise
  std::optional<socket_error_string_t> send(const CanFrame & frame) override;

  /// @brief Set the hook called for each sent frame
  /// @param callback_function INPUT hook, called on the thread that called send()
  void setOnSendCallback(send_callback_t callback_function);

  /// @brief Queue a frame for the receive callback
  /// @param frame INPUT frame to deliver
  /// @return false and drops the frame if the transport is closed, true otherwise
  bool inject(const CanFrame & frame);

private:
  void receptionLoop();

  std::mutex mutex_;
  std::condition_variable cv_;
  bool open_{false};
  bool stop_requested_{false};
  bool thread_finished_{false};
  std::deque<CanFrame> queue_;
  receive_callback_t receive_callback_;
  send_callback_t send_callback_;
  std::thread thread_;
};

}  // namespace polymath::socketcan

#endif  // SOCKETCAN_ADAPTER__IN_MEMORY_CAN_TRANSPORT_HPP_
