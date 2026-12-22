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
//
// Author: Wonho Yun

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__RESPONSE_EVIDENCE_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__RESPONSE_EVIDENCE_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace dynamixel_hardware_interface::diagnostics
{
struct ResponseEvidence
{
  uint64_t generation{0}, sequence{0}, incident{0};
  bool incident_start{false};
  int64_t captured_ns{0};
  int sdk_result{0};
  uint16_t received_bytes{0}, parser_wait_target{0}, stored_bytes{0};
  uint16_t data_length{0}, id_count{0};
  bool skip_stuffing{false};
  std::array<uint8_t, 32> ids{};
  std::array<uint8_t, 256> bytes{};
};
// Single producer and consumer. Drop the newest event when the queue is full.
class ResponseEventQueue
{
public:
  static constexpr unsigned capacity = 32;
  bool push(const ResponseEvidence & evidence) noexcept
  {
    const auto head = head_.load(std::memory_order_relaxed);
    const auto next = (head + 1) % (capacity + 1);
    if (next == tail_.load(std::memory_order_acquire)) {return false;}
    slots_[head] = evidence;
    head_.store(next, std::memory_order_release);
    return true;
  }
  bool pop(ResponseEvidence & evidence) noexcept
  {
    const auto tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {return false;}
    evidence = slots_[tail];
    tail_.store((tail + 1) % (capacity + 1), std::memory_order_release);
    return true;
  }

private:
  static_assert(std::atomic<unsigned>::is_always_lock_free);
  alignas(64) std::array<ResponseEvidence, capacity + 1> slots_{};
  alignas(64) std::atomic<unsigned> head_{0};
  alignas(64) std::atomic<unsigned> tail_{0};
};
}  // namespace dynamixel_hardware_interface::diagnostics

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DIAGNOSTICS__RESPONSE_EVIDENCE_HPP_
