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

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <system_error>
#include <thread>
#include <type_traits>
#include <vector>

#if __has_include(<catch2/catch_all.hpp>)
  #include <catch2/catch_all.hpp>  // v3
#else
  #include <catch2/catch.hpp>  // v2
#endif

#include "socketcan_adapter/in_memory_can_transport.hpp"
#include "socketcan_adapter/socketcan_adapter.hpp"

using polymath::socketcan::CanFrame;
using polymath::socketcan::CanTransport;
using polymath::socketcan::InMemoryCanTransport;
using polymath::socketcan::SocketcanAdapter;

namespace
{

constexpr std::chrono::seconds WAIT_TIMEOUT{5};
constexpr std::chrono::milliseconds QUIET_PERIOD{50};

CanFrame makeFrame(canid_t id)
{
  return CanFrame(id, std::array<unsigned char, CAN_MAX_DLC>{}, 0);
}

/// Collects delivered frame ids and lets a test wait for a count with a timeout.
class Receiver
{
public:
  void attach(CanTransport & transport)
  {
    transport.setOnReceiveCallback([this](std::unique_ptr<const CanFrame> frame) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ids_.push_back(frame->get_id());
      }
      cv_.notify_all();
    });
  }

  bool waitForCount(std::size_t count)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, WAIT_TIMEOUT, [&] { return ids_.size() >= count; });
  }

  /// Waits briefly to show nothing more arrives, which cannot be proven by a condition
  bool staysAt(std::size_t count)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_for(lock, QUIET_PERIOD, [&] { return ids_.size() > count; });
    return ids_.size() == count;
  }

  std::vector<canid_t> ids()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return ids_;
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<canid_t> ids_;
};

}  // namespace

TEST_CASE("SocketcanAdapter converts to CanTransport", "[InMemoryCanTransport]")
{
  STATIC_REQUIRE(std::is_convertible_v<std::shared_ptr<SocketcanAdapter>, std::shared_ptr<CanTransport>>);
  STATIC_REQUIRE(std::is_convertible_v<std::shared_ptr<InMemoryCanTransport>, std::shared_ptr<CanTransport>>);
}

TEST_CASE("openSocket", "[InMemoryCanTransport]")
{
  InMemoryCanTransport transport;
  REQUIRE(transport.openSocket());
  REQUIRE(transport.openSocket());
}

TEST_CASE("closeSocket", "[InMemoryCanTransport]")
{
  InMemoryCanTransport transport;
  Receiver receiver;
  receiver.attach(transport);

  SECTION("closed")
  {
    REQUIRE_FALSE(transport.closeSocket());
  }

  SECTION("open, not receiving, drops queued frames")
  {
    transport.openSocket();
    REQUIRE(transport.inject(makeFrame(1)));
    REQUIRE(transport.closeSocket());
    REQUIRE(transport.openSocket());
    REQUIRE(transport.startReceptionThread());
    REQUIRE(receiver.staysAt(0));
    REQUIRE(transport.joinReceptionThread());
  }

  SECTION("open, receiving, thread stays until joined")
  {
    transport.openSocket();
    REQUIRE(transport.startReceptionThread());
    REQUIRE(transport.closeSocket());
    REQUIRE_FALSE(transport.startReceptionThread());
    REQUIRE(transport.joinReceptionThread());
  }

  SECTION("opens again after a close")
  {
    transport.openSocket();
    transport.closeSocket();
    REQUIRE(transport.openSocket());
    REQUIRE(transport.startReceptionThread());
    REQUIRE(transport.inject(makeFrame(2)));
    REQUIRE(receiver.waitForCount(1));
    REQUIRE(transport.joinReceptionThread());
  }
}

TEST_CASE("startReceptionThread", "[InMemoryCanTransport]")
{
  InMemoryCanTransport transport;
  Receiver receiver;
  receiver.attach(transport);

  SECTION("closed")
  {
    REQUIRE_FALSE(transport.startReceptionThread());
  }

  SECTION("open, not receiving, delivers queued frames")
  {
    transport.openSocket();
    transport.inject(makeFrame(1));
    transport.inject(makeFrame(2));
    REQUIRE(receiver.staysAt(0));
    REQUIRE(transport.startReceptionThread());
    REQUIRE(receiver.waitForCount(2));
    REQUIRE(receiver.ids() == std::vector<canid_t>{1, 2});
    REQUIRE(transport.joinReceptionThread());
  }

  SECTION("open, receiving")
  {
    transport.openSocket();
    REQUIRE(transport.startReceptionThread());
    REQUIRE_FALSE(transport.startReceptionThread());
    REQUIRE(transport.joinReceptionThread());
  }
}

TEST_CASE("joinReceptionThread", "[InMemoryCanTransport]")
{
  InMemoryCanTransport transport;

  SECTION("closed, no thread")
  {
    REQUIRE_FALSE(transport.joinReceptionThread());
  }

  SECTION("closed, thread runs")
  {
    transport.openSocket();
    transport.startReceptionThread();
    transport.closeSocket();
    REQUIRE(transport.joinReceptionThread());
  }

  SECTION("open, not receiving")
  {
    transport.openSocket();
    REQUIRE_FALSE(transport.joinReceptionThread());
  }

  SECTION("open, receiving, joins and can restart")
  {
    transport.openSocket();
    REQUIRE(transport.startReceptionThread());
    REQUIRE(transport.joinReceptionThread());
    REQUIRE_FALSE(transport.joinReceptionThread());
    REQUIRE(transport.startReceptionThread());
    REQUIRE(transport.joinReceptionThread());
  }

  SECTION("a callback that does not return times out, then joins")
  {
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool release = false;
    transport.setOnReceiveCallback([&](std::unique_ptr<const CanFrame>) {
      std::unique_lock<std::mutex> lock(mutex);
      entered = true;
      cv.notify_all();
      cv.wait(lock, [&] { return release; });
    });
    transport.openSocket();
    transport.startReceptionThread();
    transport.inject(makeFrame(1));
    {
      std::unique_lock<std::mutex> lock(mutex);
      REQUIRE(cv.wait_for(lock, WAIT_TIMEOUT, [&] { return entered; }));
    }
    REQUIRE_FALSE(transport.joinReceptionThread(std::chrono::duration<float>(0.01)));
    {
      std::lock_guard<std::mutex> lock(mutex);
      release = true;
    }
    cv.notify_all();
    REQUIRE(transport.joinReceptionThread());
  }
}

TEST_CASE("inject", "[InMemoryCanTransport]")
{
  InMemoryCanTransport transport;
  Receiver receiver;
  receiver.attach(transport);

  SECTION("closed, dropped")
  {
    REQUIRE_FALSE(transport.inject(makeFrame(1)));
    transport.openSocket();
    transport.startReceptionThread();
    REQUIRE(receiver.staysAt(0));
    REQUIRE(transport.joinReceptionThread());
  }

  SECTION("open, receiving, delivered in order")
  {
    transport.openSocket();
    transport.startReceptionThread();
    for (canid_t id = 1; id <= 20; ++id) {
      REQUIRE(transport.inject(makeFrame(id)));
    }
    REQUIRE(receiver.waitForCount(20));
    std::vector<canid_t> expected;
    for (canid_t id = 1; id <= 20; ++id) {
      expected.push_back(id);
    }
    REQUIRE(receiver.ids() == expected);
    REQUIRE(transport.joinReceptionThread());
  }
}

TEST_CASE("send", "[InMemoryCanTransport]")
{
  InMemoryCanTransport transport;
  Receiver receiver;
  receiver.attach(transport);

  SECTION("closed, error string")
  {
    bool called = false;
    transport.setOnSendCallback([&](const CanFrame &) { called = true; });
    REQUIRE(transport.send(makeFrame(1)).has_value());
    REQUIRE_FALSE(called);
  }

  SECTION("open, hook runs on the caller's thread and sent frames are not received")
  {
    std::optional<std::thread::id> hook_thread;
    std::vector<canid_t> sent;
    transport.setOnSendCallback([&](const CanFrame & frame) {
      hook_thread = std::this_thread::get_id();
      sent.push_back(frame.get_id());
    });
    transport.openSocket();
    transport.startReceptionThread();
    REQUIRE_FALSE(transport.send(makeFrame(7)).has_value());
    REQUIRE(hook_thread == std::this_thread::get_id());
    REQUIRE(sent == std::vector<canid_t>{7});
    REQUIRE(receiver.staysAt(0));
    REQUIRE(transport.joinReceptionThread());
  }

  SECTION("open without a hook")
  {
    transport.openSocket();
    REQUIRE_FALSE(transport.send(makeFrame(1)).has_value());
  }
}

TEST_CASE("Concurrent joins do not join an empty thread", "[InMemoryCanTransport]")
{
  constexpr int ITERATIONS = 200;
  for (int i = 0; i < ITERATIONS; ++i) {
    InMemoryCanTransport transport;
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool release = false;
    transport.setOnReceiveCallback([&](std::unique_ptr<const CanFrame>) {
      std::unique_lock<std::mutex> lock(mutex);
      entered = true;
      cv.notify_all();
      cv.wait(lock, [&] { return release; });
    });
    transport.openSocket();
    transport.startReceptionThread();
    transport.inject(makeFrame(1));
    {
      std::unique_lock<std::mutex> lock(mutex);
      REQUIRE(cv.wait_for(lock, WAIT_TIMEOUT, [&] { return entered; }));
    }

    std::atomic<int> joined{0};
    std::atomic<int> threw{0};
    auto join = [&] {
      try {
        if (transport.joinReceptionThread(std::chrono::duration<float>(0))) {
          ++joined;
        }
      } catch (const std::system_error &) {
        ++threw;
      }
    };
    std::thread first(join);
    std::thread second(join);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    {
      std::lock_guard<std::mutex> lock(mutex);
      release = true;
    }
    cv.notify_all();
    first.join();
    second.join();

    REQUIRE(threw == 0);
    REQUIRE(joined == 1);
  }
}

TEST_CASE("Example: a reply injected from the send hook", "[InMemoryCanTransport]")
{
  auto make_frame = [](canid_t id) { return CanFrame(id, std::array<unsigned char, CAN_MAX_DLC>{}, 0); };

  InMemoryCanTransport transport;
  std::mutex sender_mutex;
  std::promise<canid_t> reply_id;

  // The receive callback takes the same lock the sender holds while it sends.
  transport.setOnReceiveCallback([&](std::unique_ptr<const CanFrame> frame) {
    std::lock_guard<std::mutex> lock(sender_mutex);
    reply_id.set_value(frame->get_id());
  });
  // The hook plays the device: it answers each sent frame with a reply.
  transport.setOnSendCallback([&](const CanFrame & request) { transport.inject(make_frame(request.get_id() + 1)); });
  transport.openSocket();
  transport.startReceptionThread();

  {
    std::lock_guard<std::mutex> lock(sender_mutex);
    REQUIRE_FALSE(transport.send(make_frame(0x100)).has_value());
  }

  auto reply = reply_id.get_future();
  REQUIRE(reply.wait_for(WAIT_TIMEOUT) == std::future_status::ready);
  REQUIRE(reply.get() == 0x101);
  REQUIRE(transport.joinReceptionThread());
}
