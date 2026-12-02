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

#ifndef TX_FAILURE_HPP_
#define TX_FAILURE_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace dhi_test
{
// Group writes have no reply. Fail exactly one host write to the selected PTY.
class TxFailure
{
public:
  TxFailure(const std::string & port, std::vector<uint8_t> packet);
  ~TxFailure();
  TxFailure(const TxFailure &) = delete;
  TxFailure & operator=(const TxFailure &) = delete;

  bool triggered() const {return triggered_;}
  bool matches(int fd, const void * data, size_t length);

private:
  std::vector<uint8_t> packet_;
  uint64_t device_;
  bool triggered_ = false;
};
}  // namespace dhi_test

#endif  // TX_FAILURE_HPP_
