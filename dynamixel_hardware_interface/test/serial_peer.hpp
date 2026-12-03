// Copyright 2026 ROBOTIS CO., LTD.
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

#ifndef SERIAL_PEER_HPP_
#define SERIAL_PEER_HPP_

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <future>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace dhi_test
{
using Bytes = std::vector<uint8_t>;

inline uint16_t crc16(const Bytes & bytes)
{
  uint16_t crc = 0;
  for (auto byte : bytes) {
    crc ^= static_cast<uint16_t>(byte) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x8005 : crc << 1;
    }
  }
  return crc;
}

// The fixed Protocol 2.0 fixtures contain no byte-stuffing sequences.
inline Bytes packet(uint8_t id, const Bytes & body)
{
  const auto size = body.size() + 2;
  Bytes bytes = {0xff, 0xff, 0xfd, 0, id, static_cast<uint8_t>(size),
    static_cast<uint8_t>(size >> 8)};
  bytes.insert(bytes.end(), body.begin(), body.end());
  auto crc = crc16(bytes);
  bytes.push_back(static_cast<uint8_t>(crc));
  bytes.push_back(static_cast<uint8_t>(crc >> 8));
  return bytes;
}

// Intermediate device CRC covers the broadcast header (including the final length)
// and the data through that device. packet() supplies the final CRC.
inline Bytes fast_status(const std::vector<std::pair<uint8_t, uint8_t>> & samples)
{
  if (samples.empty()) {throw std::invalid_argument("Empty Fast Read reply");}
  Bytes body{0x55};
  for (const auto & sample : samples) {
    body.insert(body.end(), {0, sample.first, sample.second, 0, 0});
  }
  body.resize(body.size() - 2);  // packet() appends the last device's CRC.
  auto frame = packet(254, body);
  for (size_t offset = 4; offset + 1 < body.size(); offset += 5) {
    auto crc = crc16(Bytes(frame.begin(), frame.begin() + 7 + offset));
    frame[7 + offset] = body[offset] = static_cast<uint8_t>(crc);
    frame[8 + offset] = body[offset + 1] = static_cast<uint8_t>(crc >> 8);
  }
  return body;
}

struct Exchange
{
  uint8_t id;
  Bytes request;
  Bytes response;  // Status body, or empty for a transmit-only packet / timeout.
};

class SerialPeer
{
public:
  SerialPeer()
  : fd_(posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC))
  {
    if (fd_ < 0) {
      throw std::runtime_error("posix_openpt failed");
    }
    if (grantpt(fd_) || unlockpt(fd_)) {
      close(fd_);
      throw std::runtime_error("Cannot unlock pseudo-terminal");
    }
    char path[128];
    if (ptsname_r(fd_, path, sizeof(path)) != 0) {
      close(fd_);
      throw std::runtime_error("Cannot resolve pseudo-terminal");
    }
    path_ = path;
    // The SDK briefly closes and reopens the slave while setting the baud rate.
    // Keep the master from observing a spurious hangup in that interval.
    slave_ = open(path, O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (slave_ < 0) {
      close(fd_);
      throw std::runtime_error("Cannot open test slave");
    }
  }

  SerialPeer(const SerialPeer &) = delete;
  SerialPeer & operator=(const SerialPeer &) = delete;
  ~SerialPeer()
  {
    close(slave_);
    close(fd_);
  }
  const std::string & path() const {return path_;}

  using Responder = std::function<Bytes(const Bytes &)>;

  // Read complete wire frames; a different length must fail just like a different opcode.
  // Drain pending bytes even when the host action finished with a transmit-only operation.
  template<typename Action>
  void serve(const Responder & respond, Action action)
  {
    std::atomic<bool> done{false};
    auto peer = std::async(std::launch::async, [&] {listen(respond, done);});
    try {
      action();
    } catch (...) {
      done.store(true);
      peer.get();
      throw;
    }
    done.store(true);
    peer.get();
  }

  template<typename Action>
  void run(const std::vector<Exchange> & script, Action action)
  {
    size_t next = 0;
    serve([&](const Bytes & frame) -> Bytes {
        if (next == script.size()) {
          ADD_FAILURE() << "Unexpected packet " << ::testing::PrintToString(frame);
          return {};
        }
        const auto & step = script[next++];
        EXPECT_EQ(frame, packet(step.id, step.request)) << "Packet " << next;
        return step.response.empty() ? Bytes{} : packet(step.id, step.response);
      }, action);
    EXPECT_EQ(next, script.size());
  }

private:
  void listen(const Responder & respond, const std::atomic<bool> & done)
  {
    Bytes pending;
    for (;; ) {
      const bool finishing = done.load();
      pollfd event{fd_, POLLIN, 0};
      int ready = poll(&event, 1, finishing ? 0 : 10);
      if (ready < 0 && errno == EINTR) {continue;}
      ASSERT_GE(ready, 0);
      if (!ready) {
        if (finishing) {break;}
        continue;
      }
      uint8_t chunk[256];
      auto count = ::read(fd_, chunk, sizeof(chunk));
      ASSERT_GT(count, 0);
      pending.insert(pending.end(), chunk, chunk + count);
      while (pending.size() >= 7) {
        size_t length = 7u + pending[5] + (pending[6] << 8);
        ASSERT_GE(length, 10u);
        if (pending.size() < length) {break;}
        Bytes frame(pending.begin(), pending.begin() + length);
        pending.erase(pending.begin(), pending.begin() + length);
        Bytes response = respond(frame);
        if (!response.empty()) {
          const auto count_written = ::write(fd_, response.data(), response.size());
          ASSERT_EQ(count_written, static_cast<ssize_t>(response.size()));
        }
      }
    }
    EXPECT_TRUE(pending.empty());
  }

  int fd_;
  int slave_;
  std::string path_;
};
}  // namespace dhi_test

#endif  // SERIAL_PEER_HPP_
