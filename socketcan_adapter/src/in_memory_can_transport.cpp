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

#include "socketcan_adapter/in_memory_can_transport.hpp"

#include <memory>
#include <utility>

namespace polymath::socketcan
{

InMemoryCanTransport::~InMemoryCanTransport()
{
  joinReceptionThread(std::chrono::duration<float>(0));
}

bool InMemoryCanTransport::openSocket()
{
  std::lock_guard<std::mutex> lock(mutex_);
  open_ = true;
  return true;
}

bool InMemoryCanTransport::closeSocket()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!open_) {
    return false;
  }
  open_ = false;
  queue_.clear();
  return true;
}

bool InMemoryCanTransport::setOnReceiveCallback(receive_callback_t && callback_function)
{
  std::lock_guard<std::mutex> lock(mutex_);
  receive_callback_ = std::move(callback_function);
  return true;
}

bool InMemoryCanTransport::startReceptionThread()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!open_ || thread_.joinable()) {
    return false;
  }
  stop_requested_ = false;
  thread_finished_ = false;
  thread_ = std::thread(&InMemoryCanTransport::receptionLoop, this);
  return true;
}

bool InMemoryCanTransport::joinReceptionThread(const std::chrono::duration<float> & timeout_s)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!thread_.joinable()) {
    return false;
  }
  stop_requested_ = true;
  cv_.notify_all();
  if (timeout_s.count() <= 0.0F) {
    cv_.wait(lock, [this] { return thread_finished_; });
  } else if (!cv_.wait_for(lock, timeout_s, [this] { return thread_finished_; })) {
    return false;
  }
  if (!thread_.joinable()) {
    return false;  // another caller joined it while this one waited
  }
  std::thread finished = std::move(thread_);
  lock.unlock();
  finished.join();
  return true;
}

std::optional<InMemoryCanTransport::socket_error_string_t> InMemoryCanTransport::send(const CanFrame & frame)
{
  send_callback_t hook;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!open_) {
      return socket_error_string_t("InMemoryCanTransport is closed");
    }
    hook = send_callback_;
  }
  if (hook) {
    hook(frame);
  }
  return std::nullopt;
}

void InMemoryCanTransport::setOnSendCallback(send_callback_t callback_function)
{
  std::lock_guard<std::mutex> lock(mutex_);
  send_callback_ = std::move(callback_function);
}

bool InMemoryCanTransport::inject(const CanFrame & frame)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!open_) {
      return false;
    }
    queue_.push_back(frame);
  }
  cv_.notify_all();
  return true;
}

void InMemoryCanTransport::receptionLoop()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    cv_.wait(lock, [this] { return stop_requested_ || (open_ && !queue_.empty()); });
    if (stop_requested_) {
      break;
    }
    auto frame = std::make_unique<const CanFrame>(std::move(queue_.front()));
    queue_.pop_front();
    const auto callback = receive_callback_;
    lock.unlock();
    if (callback) {
      callback(std::move(frame));
    }
    lock.lock();
  }
  thread_finished_ = true;
  cv_.notify_all();
}

}  // namespace polymath::socketcan
