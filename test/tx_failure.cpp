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

#include "tx_failure.hpp"

#include <dlfcn.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace
{
thread_local dhi_test::TxFailure * active_failure = nullptr;
}  // namespace

namespace dhi_test
{
TxFailure::TxFailure(const std::string & port, std::vector<uint8_t> packet)
: packet_(std::move(packet))
{
  struct stat status{};
  if (stat(port.c_str(), &status) != 0) {
    throw std::runtime_error("Cannot identify test port");
  }
  device_ = status.st_rdev;
  active_failure = this;
}

TxFailure::~TxFailure()
{
  active_failure = nullptr;
}

bool TxFailure::matches(int fd, const void * data, size_t length)
{
  if (triggered_ || length != packet_.size()) {return false;}
  struct stat status{};
  if (fstat(fd, &status) != 0 || status.st_rdev != device_ ||
    std::memcmp(data, packet_.data(), length) != 0)
  {
    return false;
  }
  triggered_ = true;
  return true;
}
}  // namespace dhi_test

// Interpose only in the test executable. All other descriptors, threads and packets
// go through libc, including subsequent unicast torque writes to the same port.
extern "C" ssize_t write(int fd, const void * data, size_t length)
{
  if (active_failure && active_failure->matches(fd, data, length)) {
    errno = EIO;
    return -1;
  }
  static auto libc_write = reinterpret_cast<decltype(& ::write)>(dlsym(RTLD_NEXT, "write"));
  return libc_write(fd, data, length);
}
