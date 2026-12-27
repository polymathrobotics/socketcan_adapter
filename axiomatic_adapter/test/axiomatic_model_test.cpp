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

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#if __has_include(<catch2/catch_all.hpp>)
  #include <catch2/catch_all.hpp>  // v3
#else
  #include <catch2/catch.hpp>  // v2
#endif
#include "axiomatic_adapter/axiomatic_adapter.hpp"
#include "axiomatic_adapter/axiomatic_model.hpp"
#include "axiomatic_adapter/models/ax140900.hpp"
#include "axiomatic_adapter/models/ax142100a.hpp"

using polymath::socketcan::CanFrame;
using polymath::socketcan::IdType;

namespace
{

CanFrame makeFrame(canid_t id, bool extended, const std::vector<unsigned char> & payload)
{
  std::array<unsigned char, CAN_MAX_DLC> data = {0};
  std::copy(payload.begin(), payload.end(), data.begin());
  CanFrame frame;
  frame.set_can_id(id);
  if (extended) {
    frame.set_id_as_extended();
  }
  frame.set_len(static_cast<unsigned char>(payload.size()));
  frame.set_data(data);
  return frame;
}

void requireSameFrame(const CanFrame & actual, const CanFrame & expected)
{
  REQUIRE(actual.get_id_type() == expected.get_id_type());
  REQUIRE(actual.get_id() == expected.get_id());
  REQUIRE(actual.get_len() == expected.get_len());
  REQUIRE(actual.get_data() == expected.get_data());
}

std::vector<uint8_t> concat(const std::vector<uint8_t> & a, const std::vector<uint8_t> & b)
{
  std::vector<uint8_t> out(a);
  out.insert(out.end(), b.begin(), b.end());
  return out;
}

// UMAX142100A Figure 3: ID 0x18F00401, 29-bit, 8 data bytes
const std::vector<uint8_t> AX142100A_MANUAL_EXAMPLE = {
  0x41, 0x58, 0x49, 0x4F, 0x28, 0x4E, 0x01, 0x00, 0x00, 0x0D, 0x00, 0x18,
  0x01, 0x04, 0xF0, 0x18, 0x12, 0x44, 0x21, 0x55, 0x61, 0x09, 0x01, 0x02,
};
const CanFrame AX142100A_MANUAL_FRAME = makeFrame(0x18F00401, true, {0x12, 0x44, 0x21, 0x55, 0x61, 0x09, 0x01, 0x02});

}  // namespace

TEST_CASE("AX142100A matches the manual example", "[model][ax142100a]")
{
  SECTION("decode")
  {
    const auto result =
      polymath::can::ax142100a::Ax142100a().decode(AX142100A_MANUAL_EXAMPLE.data(), AX142100A_MANUAL_EXAMPLE.size());
    REQUIRE(result.diagnostics.empty());
    REQUIRE(1 == result.frames.size());
    requireSameFrame(result.frames[0], AX142100A_MANUAL_FRAME);
  }

  SECTION("encode")
  {
    REQUIRE(AX142100A_MANUAL_EXAMPLE == polymath::can::ax142100a::Ax142100a().encode(AX142100A_MANUAL_FRAME));
  }
}

TEST_CASE("AX142100A returns raw data payloads separately from CAN frames", "[model][ax142100a]")
{
  const std::vector<uint8_t> raw = {
    0x41, 0x58, 0x49, 0x4F, 0x28, 0x4E, 0x01, 0x00, 0x00, 0x04, 0x00, 0x40, 'a', 'b', 'c'};
  const auto stream = concat(raw, AX142100A_MANUAL_EXAMPLE);

  const auto result = polymath::can::ax142100a::Ax142100a().decode(stream.data(), stream.size());
  REQUIRE(result.diagnostics.empty());
  REQUIRE(1 == result.raw_data.size());
  REQUIRE(std::vector<uint8_t>{'a', 'b', 'c'} == result.raw_data[0]);
  REQUIRE(1 == result.frames.size());
  requireSameFrame(result.frames[0], AX142100A_MANUAL_FRAME);
}

TEST_CASE("AX142100A decodes a captured scale print message", "[model][ax142100a]")
{
  // Captured from an AX142100A serial channel: form feed + two text lines, status 0x4F (raw, length nibble capped)
  const std::string text = "\x0c\r\nLOAD        0 LB\r\nTOTAL -518882 LB\r\n";
  std::vector<uint8_t> message = {0x41, 0x58, 0x49, 0x4F, 0x28, 0x4E, 0x01, 0x00, 0x00, 0x28, 0x00, 0x4F};
  message.insert(message.end(), text.begin(), text.end());

  const auto result = polymath::can::ax142100a::Ax142100a().decode(message.data(), message.size());
  REQUIRE(result.diagnostics.empty());
  REQUIRE(result.frames.empty());
  REQUIRE(1 == result.raw_data.size());
  REQUIRE(text == std::string(result.raw_data[0].begin(), result.raw_data[0].end()));
}

TEST_CASE("AX140900 encodes a CAN Stream message with all CAN_MAX_DLC data bytes", "[model][ax140900]")
{
  const std::vector<uint8_t> expected = {
    'A',  'X',  'I',  'O',  0xBA, 0x36, 0x01, 0x00, 0x00, 0x0B, 0x00,  // header, 11-byte body
    0x54,  // CB: 2-byte TS, extended, DLC 4
    0xC0, 0x46,  // time stamp
    0x01, 0x04, 0xF0, 0x18,  // ID
    0x01, 0x02, 0x03, 0x04, 0x00, 0x00, 0x00, 0x00,  // data: 4 declared, 4 past the body length
  };
  REQUIRE(
    expected == polymath::can::ax140900::Ax140900().encode(makeFrame(0x18F00401, true, {0x01, 0x02, 0x03, 0x04})));
}

TEST_CASE("AX140900 decodes packed frames and skips non-CAN content", "[model][ax140900]")
{
  const std::vector<uint8_t> can_stream = {
    'A',  'X',  'I',  'O',  0xBA, 0x36, 0x01, 0x00, 0x00, 0x15, 0x00,  // CAN Stream, 21-byte body
    0x02, 0x23, 0x01, 0xAA, 0xBB,  // no TS, standard 0x123, DLC 2
    0x80, 0x00, 0x00, 0x00, 0x00,  // notification frame
    0x71, 0x01, 0x02, 0x03, 0x04, 0x01, 0x00, 0xF0, 0x18, 0xCC,  // 4-byte TS, extended 0x18F00001, DLC 1
    0x01,  // truncated: DLC 1 frame with no ID
  };
  const std::vector<uint8_t> heartbeat = {'A', 'X', 'I', 'O', 0xBA, 0x36, 0x04, 0x00, 0x00, 0x00, 0x00};
  const auto stream = concat(can_stream, heartbeat);

  const auto result = polymath::can::ax140900::Ax140900().decode(stream.data(), stream.size());
  REQUIRE(2 == result.frames.size());
  requireSameFrame(result.frames[0], makeFrame(0x123, false, {0xAA, 0xBB}));
  requireSameFrame(result.frames[1], makeFrame(0x18F00001, true, {0xCC}));
  // notification, truncated frame, heartbeat
  REQUIRE(3 == result.diagnostics.size());
}

TEST_CASE("AX140900 drops the rest of a body after an invalid CAN data length", "[model][ax140900]")
{
  // Two 11-bit frames, the second one declares 15 data bytes
  const std::vector<uint8_t> message = {
    0x41, 0x58, 0x49, 0x4F, 0xBA, 0x36, 0x01, 0x00, 0x00, 0x16, 0x00,  // header, 22 bytes in body
    0x01, 0x23, 0x01, 0xAA,  // valid frame
    0x0F, 0x23, 0x01, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E};

  const auto result = polymath::can::ax140900::Ax140900().decode(message.data(), message.size());

  REQUIRE(result.frames.size() == 1);
  requireSameFrame(result.frames[0], makeFrame(0x123, false, {0xAA}));
  REQUIRE(result.diagnostics.size() == 1);
  REQUIRE(result.diagnostics[0].find("DROP: CAN data length 15") == 0);
}

TEST_CASE("Models round trip", "[model]")
{
  const std::vector<CanFrame> frames = {
    makeFrame(0x123, false, {0x01, 0x02, 0x03}),
    makeFrame(0x18F00401, true, {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08}),
    makeFrame(0x7FF, false, {}),
  };

  for (const auto & name : polymath::can::modelNames()) {
    INFO("model " << name);
    const auto model = polymath::can::makeModel(name);
    for (const auto & frame : frames) {
      const auto message = model->encode(frame);
      const auto result = model->decode(message.data(), message.size());
      REQUIRE(1 == result.frames.size());
      requireSameFrame(result.frames[0], frame);
    }
  }
}

TEST_CASE("Models reject another model's Protocol ID", "[model]")
{
  const auto result =
    polymath::can::ax140900::Ax140900().decode(AX142100A_MANUAL_EXAMPLE.data(), AX142100A_MANUAL_EXAMPLE.size());
  REQUIRE(result.frames.empty());
  REQUIRE(1 == result.diagnostics.size());
  REQUIRE(std::string::npos != result.diagnostics[0].find("wrong --model"));
}

TEST_CASE("Models leave an incomplete message unconsumed", "[model]")
{
  const polymath::can::ax142100a::Ax142100a model;
  SECTION("a buffer shorter than a header")
  {
    const std::vector<uint8_t> partial(AX142100A_MANUAL_EXAMPLE.begin(), AX142100A_MANUAL_EXAMPLE.begin() + 5);
    const auto result = model.decode(partial.data(), partial.size());
    REQUIRE(result.frames.empty());
    REQUIRE(result.diagnostics.empty());
    REQUIRE(0 == result.consumed);
  }

  SECTION("a header whose body has not all arrived")
  {
    const std::vector<uint8_t> partial(AX142100A_MANUAL_EXAMPLE.begin(), AX142100A_MANUAL_EXAMPLE.end() - 1);
    const auto result = model.decode(partial.data(), partial.size());
    REQUIRE(result.frames.empty());
    REQUIRE(result.diagnostics.empty());
    REQUIRE(0 == result.consumed);
  }

  SECTION("a complete message followed by the start of the next")
  {
    const std::vector<uint8_t> next_start(AX142100A_MANUAL_EXAMPLE.begin(), AX142100A_MANUAL_EXAMPLE.begin() + 5);
    const auto buffer = concat(AX142100A_MANUAL_EXAMPLE, next_start);
    const auto result = model.decode(buffer.data(), buffer.size());
    REQUIRE(1 == result.frames.size());
    REQUIRE(AX142100A_MANUAL_EXAMPLE.size() == result.consumed);
  }

  SECTION("the rest of the message completes it")
  {
    const std::vector<uint8_t> first(AX142100A_MANUAL_EXAMPLE.begin(), AX142100A_MANUAL_EXAMPLE.begin() + 14);
    const std::vector<uint8_t> second(AX142100A_MANUAL_EXAMPLE.begin() + 14, AX142100A_MANUAL_EXAMPLE.end());
    REQUIRE(model.decode(first.data(), first.size()).frames.empty());
    const auto joined = concat(first, second);
    REQUIRE(1 == model.decode(joined.data(), joined.size()).frames.size());
  }
}

TEST_CASE("Models consume a buffer that does not carry their Protocol ID", "[model]")
{
  const auto result =
    polymath::can::ax140900::Ax140900().decode(AX142100A_MANUAL_EXAMPLE.data(), AX142100A_MANUAL_EXAMPLE.size());
  REQUIRE(AX142100A_MANUAL_EXAMPLE.size() == result.consumed);
}

TEST_CASE("Model names map to their classes", "[model]")
{
  REQUIRE(2 == polymath::can::modelNames().size());
  REQUIRE(
    nullptr != dynamic_cast<const polymath::can::ax140900::Ax140900 *>(polymath::can::makeModel("ax140900").get()));
  REQUIRE(
    nullptr != dynamic_cast<const polymath::can::ax142100a::Ax142100a *>(polymath::can::makeModel("ax142100a").get()));
  REQUIRE_THROWS_AS(polymath::can::makeModel("bogus"), std::invalid_argument);
}

TEST_CASE("Only models that forward serial data support raw data", "[model]")
{
  REQUIRE_FALSE(polymath::can::makeModel("ax140900")->supportsRawData());
  REQUIRE(polymath::can::makeModel("ax142100a")->supportsRawData());
}

TEST_CASE("AxiomaticAdapter rejects a null model", "[model]")
{
  REQUIRE_THROWS_AS(
    polymath::can::AxiomaticAdapter(
      "192.168.0.34",
      "4000",
      [](std::unique_ptr<const CanFrame> /*frame*/) {},
      [](polymath::can::AxiomaticAdapter::socket_error_string_t /*error*/) {},
      polymath::can::AxiomaticAdapter::DEFAULT_SOCKET_RECEIVE_TIMEOUT_MS,
      true,
      nullptr),
    std::invalid_argument);
}

TEST_CASE("AxiomaticAdapter receives raw data alongside CAN frames", "[adapter][ax142100a]")
{
  const int server = socket(AF_INET, SOCK_STREAM, 0);
  REQUIRE(0 <= server);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = 0;
  REQUIRE(0 == bind(server, reinterpret_cast<sockaddr *>(&address), sizeof(address)));
  REQUIRE(0 == listen(server, 1));
  socklen_t address_size = sizeof(address);
  REQUIRE(0 == getsockname(server, reinterpret_cast<sockaddr *>(&address), &address_size));

  polymath::can::AxiomaticAdapter adapter(
    "127.0.0.1",
    std::to_string(ntohs(address.sin_port)),
    [](std::unique_ptr<const CanFrame> /*frame*/) {},
    [](polymath::can::AxiomaticAdapter::socket_error_string_t /*error*/) {},
    polymath::can::AxiomaticAdapter::DEFAULT_SOCKET_RECEIVE_TIMEOUT_MS,
    true,
    std::make_unique<polymath::can::ax142100a::Ax142100a>());
  REQUIRE(adapter.openSocket());
  const int client = accept(server, nullptr, nullptr);
  REQUIRE(0 <= client);

  const std::vector<uint8_t> raw_message = {
    0x41, 0x58, 0x49, 0x4F, 0x28, 0x4E, 0x01, 0x00, 0x00, 0x04, 0x00, 0x40, 'a', 'b', 'c'};
  std::optional<CanFrame> frame;
  std::vector<uint8_t> raw_data;

  SECTION("raw data only is not an error")
  {
    REQUIRE(static_cast<ssize_t>(raw_message.size()) == write(client, raw_message.data(), raw_message.size()));
    REQUIRE(!adapter.receive(frame, raw_data).has_value());
    REQUIRE(!frame.has_value());
    REQUIRE(std::vector<uint8_t>{'a', 'b', 'c'} == raw_data);
  }

  SECTION("raw data and a CAN frame in one read")
  {
    const auto both = concat(raw_message, AX142100A_MANUAL_EXAMPLE);
    REQUIRE(static_cast<ssize_t>(both.size()) == write(client, both.data(), both.size()));
    REQUIRE(!adapter.receive(frame, raw_data).has_value());
    REQUIRE(frame.has_value());
    requireSameFrame(*frame, AX142100A_MANUAL_FRAME);
    REQUIRE(std::vector<uint8_t>{'a', 'b', 'c'} == raw_data);
  }

  SECTION("a message split across reads is delivered once it is complete")
  {
    const size_t split = 14;
    REQUIRE(static_cast<ssize_t>(split) == write(client, raw_message.data(), split));
    REQUIRE(!adapter.receive(frame, raw_data).has_value());
    REQUIRE(!frame.has_value());
    REQUIRE(raw_data.empty());

    const size_t rest = raw_message.size() - split;
    REQUIRE(static_cast<ssize_t>(rest) == write(client, raw_message.data() + split, rest));
    REQUIRE(!adapter.receive(frame, raw_data).has_value());
    REQUIRE(std::vector<uint8_t>{'a', 'b', 'c'} == raw_data);
  }

  SECTION("the CAN-only overload still reports raw-only traffic as an error")
  {
    REQUIRE(static_cast<ssize_t>(raw_message.size()) == write(client, raw_message.data(), raw_message.size()));
    CanFrame can_frame;
    REQUIRE(adapter.receive(can_frame).has_value());
  }

  close(client);
  close(server);
}

namespace
{

/// An AX142100A adapter connected to a server in this process, which writes the bytes the test chooses
class LoopbackConverter
{
public:
  LoopbackConverter()
  : server_(socket(AF_INET, SOCK_STREAM, 0))
  , adapter_(
      "127.0.0.1",
      std::to_string(listenOnLoopback(server_)),
      [](std::unique_ptr<const CanFrame> /*frame*/) {},
      [](polymath::can::AxiomaticAdapter::socket_error_string_t /*error*/) {},
      polymath::can::AxiomaticAdapter::DEFAULT_SOCKET_RECEIVE_TIMEOUT_MS,
      true,
      std::make_unique<polymath::can::ax142100a::Ax142100a>())
  {
    REQUIRE(adapter_.openSocket());
    client_ = accept(server_, nullptr, nullptr);
    REQUIRE(0 <= client_);
  }

  ~LoopbackConverter()
  {
    close(client_);
    close(server_);
  }

  LoopbackConverter(const LoopbackConverter &) = delete;
  LoopbackConverter & operator=(const LoopbackConverter &) = delete;

  /// What one receive returned
  struct Received
  {
    std::optional<std::string> error;
    std::optional<CanFrame> frame;
    std::vector<uint8_t> raw_data;
  };

  /// Writes message in pieces cut at the given offsets, with one receive after each piece, so each is its own read
  std::vector<Received> sendInPieces(const std::vector<uint8_t> & message, std::vector<size_t> cuts)
  {
    cuts.push_back(message.size());
    std::vector<Received> received;
    size_t start = 0;
    for (const size_t end : cuts) {
      REQUIRE(static_cast<ssize_t>(end - start) == write(client_, message.data() + start, end - start));
      Received result;
      result.error = adapter_.receive(result.frame, result.raw_data);
      received.push_back(std::move(result));
      start = end;
    }
    return received;
  }

private:
  static uint16_t listenOnLoopback(int server)
  {
    REQUIRE(0 <= server);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    REQUIRE(0 == bind(server, reinterpret_cast<sockaddr *>(&address), sizeof(address)));
    REQUIRE(0 == listen(server, 1));
    socklen_t address_size = sizeof(address);
    REQUIRE(0 == getsockname(server, reinterpret_cast<sockaddr *>(&address), &address_size));
    return ntohs(address.sin_port);
  }

  int server_;
  int client_{-1};
  polymath::can::AxiomaticAdapter adapter_;
};

/// Every piece but the last is only part of a message, so nothing is delivered and nothing is an error
void requireNothingUntilTheLastPiece(const std::vector<LoopbackConverter::Received> & received)
{
  for (size_t i = 0; i + 1 < received.size(); ++i) {
    INFO("piece " << i);
    REQUIRE(!received[i].error.has_value());
    REQUIRE(!received[i].frame.has_value());
    REQUIRE(received[i].raw_data.empty());
  }
  REQUIRE(!received.back().error.has_value());
}

}  // namespace

TEST_CASE("AxiomaticAdapter reassembles a raw data message split across several reads", "[adapter][ax142100a]")
{
  const std::vector<uint8_t> raw_message = {
    0x41, 0x58, 0x49, 0x4F, 0x28, 0x4E, 0x01, 0x00, 0x00, 0x04, 0x00, 0x40, 'a', 'b', 'c'};
  LoopbackConverter converter;
  std::vector<size_t> cuts;

  SECTION("in three pieces, the first ending inside the header")
  {
    cuts = {5, 12};
  }

  SECTION("with the first piece the whole header")
  {
    cuts = {11, 13};
  }

  SECTION("one byte at a time")
  {
    for (size_t cut = 1; cut < raw_message.size(); ++cut) {
      cuts.push_back(cut);
    }
  }

  const auto received = converter.sendInPieces(raw_message, cuts);
  requireNothingUntilTheLastPiece(received);
  REQUIRE(!received.back().frame.has_value());
  REQUIRE(std::vector<uint8_t>{'a', 'b', 'c'} == received.back().raw_data);
}

TEST_CASE("AxiomaticAdapter reassembles a CAN frame split inside its body", "[adapter][ax142100a]")
{
  LoopbackConverter converter;
  std::vector<size_t> cuts;

  // offsets: 0-10 header, 11 status byte, 12-15 29-bit ID, 16-23 data
  SECTION("after the status byte")
  {
    cuts = {12};
  }

  SECTION("inside the ID")
  {
    cuts = {14};
  }

  SECTION("inside the data")
  {
    cuts = {20};
  }

  SECTION("in three pieces, inside the ID and inside the data")
  {
    cuts = {14, 20};
  }

  SECTION("one byte at a time")
  {
    for (size_t cut = 1; cut < AX142100A_MANUAL_EXAMPLE.size(); ++cut) {
      cuts.push_back(cut);
    }
  }

  const auto received = converter.sendInPieces(AX142100A_MANUAL_EXAMPLE, cuts);
  requireNothingUntilTheLastPiece(received);
  REQUIRE(received.back().frame.has_value());
  requireSameFrame(*received.back().frame, AX142100A_MANUAL_FRAME);
  REQUIRE(received.back().raw_data.empty());
}

TEST_CASE("AxiomaticAdapter delivers the complete message of a read that ends inside the next", "[adapter][ax142100a]")
{
  LoopbackConverter converter;
  const auto two_messages = concat(AX142100A_MANUAL_EXAMPLE, AX142100A_MANUAL_EXAMPLE);
  const size_t first_end = AX142100A_MANUAL_EXAMPLE.size();

  // the first read holds the first frame and the start of the second, which the next read completes
  const auto received = converter.sendInPieces(two_messages, {first_end + 14});
  REQUIRE(2 == received.size());
  REQUIRE(!received[0].error.has_value());
  REQUIRE(received[0].frame.has_value());
  requireSameFrame(*received[0].frame, AX142100A_MANUAL_FRAME);
  REQUIRE(!received[1].error.has_value());
  REQUIRE(received[1].frame.has_value());
  requireSameFrame(*received[1].frame, AX142100A_MANUAL_FRAME);
}

TEST_CASE("AxiomaticAdapter reports a receive timeout as a timeout", "[adapter]")
{
  const int server = socket(AF_INET, SOCK_STREAM, 0);
  REQUIRE(0 <= server);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = 0;
  REQUIRE(0 == bind(server, reinterpret_cast<sockaddr *>(&address), sizeof(address)));
  REQUIRE(0 == listen(server, 1));
  socklen_t address_size = sizeof(address);
  REQUIRE(0 == getsockname(server, reinterpret_cast<sockaddr *>(&address), &address_size));

  polymath::can::AxiomaticAdapter adapter("127.0.0.1", std::to_string(ntohs(address.sin_port)));
  REQUIRE(adapter.openSocket());
  const int client = accept(server, nullptr, nullptr);
  REQUIRE(0 <= client);

  CanFrame frame;
  const auto error = adapter.receive(frame);  // the server sends nothing
  REQUIRE(error.has_value());
  REQUIRE("Receive operation timed out" == *error);

  close(client);
  close(server);
}
