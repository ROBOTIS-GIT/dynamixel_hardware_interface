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

#include "dynamixel_hardware_interface/diagnostics/startup_journal.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <fstream>
#include <stdexcept>
#include <system_error>
#include <utility>

#include "rclcpp/serialization.hpp"

namespace dynamixel_hardware_interface::diagnostics
{
namespace
{
using Array = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
constexpr std::size_t kMaximumRecordBytes = 1024UL * 1024UL;

void add(Status & status, const std::string & key, const std::string & text)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = text;
  status.values.push_back(std::move(item));
}

std::string get(const Status & status, const std::string & key)
{
  for (const auto & item : status.values) {
    if (item.key == key) {return item.value;}
  }
  throw std::runtime_error("Missing startup record field: " + key);
}

class FileDescriptor
{
public:
  explicit FileDescriptor(int fd)
  : fd_(fd)
  {
    if (fd_ < 0) {throw std::system_error(errno, std::generic_category(), "open journal");}
  }
  ~FileDescriptor() {::close(fd_);}
  FileDescriptor(const FileDescriptor &) = delete;
  FileDescriptor & operator=(const FileDescriptor &) = delete;
  int get() const {return fd_;}
  void sync() const
  {
    if (::fsync(fd_) != 0) {
      throw std::system_error(errno, std::generic_category(), "fsync journal");
    }
  }

private:
  int fd_;
};
}  // namespace

std::filesystem::path startupRunDirectory(const std::string & directory, const std::string & run_id)
{
  if (!std::filesystem::path(directory).is_absolute() || run_id.empty() ||
    run_id.size() > 96 || run_id == "." || run_id == ".." ||
    run_id.find_first_not_of(
      "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-") != std::string::npos)
  {
    throw std::invalid_argument("startup journal needs an absolute directory and a safe run ID");
  }
  return std::filesystem::path(directory) / run_id;
}

std::string startupComponentFilename(const std::string & component)
{
  if (component.empty() || component.size() > 100) {
    throw std::invalid_argument("startup journal component name must be 1..100 bytes");
  }
  constexpr char hex[] = "0123456789abcdef";
  std::string name;
  for (const unsigned char byte : component) {
    name += hex[byte >> 4];
    name += hex[byte & 15];
  }
  return name + ".cdr";
}

StartupJournal::StartupJournal(
  const std::string & directory, std::string run_id, std::string component)
: path_(startupRunDirectory(directory, run_id) / startupComponentFilename(component)),
  run_id_(std::move(run_id)), component_(std::move(component)),
  attempt_id_(std::to_string(::getpid()) + "-" + std::to_string(steadyNowNs()))
{
  std::filesystem::create_directories(path_.parent_path());
}

void StartupJournal::record(
  const HealthFrame & frame, const std::string & port,
  const std::vector<DeviceIdentity> & devices)
{
  if (frame.phase != Phase::Initializing && frame.phase != Phase::Ready &&
    frame.phase != Phase::Failed)
  {
    throw std::invalid_argument("journal is only for on_init start/result");
  }
  auto message = makeDiagnostics(frame, component_, port, devices, steadyNowNs(), 500000000);
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  message.header.stamp = rclcpp::Time(now_ns, RCL_SYSTEM_TIME);
  auto & bus = message.status.front();
  add(bus, "startup_schema", "1");
  add(bus, "run_id", run_id_);
  add(bus, "attempt_id", attempt_id_);
  add(bus, "component", component_);
  add(bus, "recorded_at_unix_ns", std::to_string(now_ns));

  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<Array> serializer;
  serializer.serialize_message(&message, &serialized);
  const auto & bytes = serialized.get_rcl_serialized_message();
  if (bytes.buffer_length > kMaximumRecordBytes) {
    throw std::length_error("startup record too big");
  }
  const auto temporary = path_.string() + "." + attempt_id_ + ".tmp";
  try {
    FileDescriptor file(::open(temporary.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600));
    std::size_t offset = 0;
    while (offset < bytes.buffer_length) {
      const auto written = ::write(file.get(), bytes.buffer + offset, bytes.buffer_length - offset);
      if (written < 0 && errno == EINTR) {continue;}
      if (written <= 0) {throw std::system_error(errno, std::generic_category(), "write journal");}
      offset += static_cast<std::size_t>(written);
    }
    file.sync();
    std::filesystem::rename(temporary, path_);
    FileDescriptor directory(::open(path_.parent_path().c_str(),
        O_RDONLY | O_DIRECTORY | O_CLOEXEC));
    directory.sync();
  } catch (...) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    throw;
  }
}

Array readStartupRecord(const std::filesystem::path & path)
{
  // Read size and contents from the same file handle in case the path is replaced.
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  if (!input) {throw std::runtime_error("Cannot open startup record: " + path.string());}
  const auto size = input.tellg();
  if (size <= 0 || size > static_cast<std::streamoff>(kMaximumRecordBytes)) {
    throw std::runtime_error("Invalid startup record size");
  }
  rclcpp::SerializedMessage serialized(static_cast<std::size_t>(size));
  auto & bytes = serialized.get_rcl_serialized_message();
  input.seekg(0);
  if (!input.read(reinterpret_cast<char *>(bytes.buffer), size)) {
    throw std::runtime_error("Incomplete startup record");
  }
  bytes.buffer_length = static_cast<std::size_t>(size);
  Array record;
  rclcpp::Serialization<Array> serializer;
  serializer.deserialize_message(&serialized, &record);
  return record;
}

Status replayStartupRecord(
  const Array & record, const std::string & run_id, int64_t now_unix_ns,
  std::chrono::nanoseconds incomplete_timeout)
{
  if (record.status.empty()) {throw std::runtime_error("Empty startup record");}
  Status status = record.status.front();
  if (get(status, "startup_schema") != "1" || get(status, "run_id") != run_id) {
    throw std::runtime_error("Startup record schema/run ID mismatch");
  }
  const auto component = get(status, "component");
  const auto phase = get(status, "phase");
  const auto age = now_unix_ns - std::stoll(get(status, "recorded_at_unix_ns"));
  status.name = "dhi_startup/" + component;
  add(status, "report_scope", "initialization_history_only; not live hardware health");
  add(status, "record_age_ms", std::to_string(std::max<int64_t>(age, 0) / 1000000));
  add(status, "clock_moved_backwards", age < 0 ? "true" : "false");
  if (phase == "FAILED") {
    status.level = Status::ERROR;
    status.message = "Recorded initialization failure at " + get(status, "stage") +
      "; target ID=" + get(status, "target_id") + " (DHI result=" +
      get(status, "stage_result") + ")";
  } else if (phase == "READY_NO_RUNTIME_SAMPLE") {
    status.level = Status::OK;
    status.message = "Initialization completed; runtime/activation health is reported separately";
  } else if (phase == "INITIALIZING") {
    status.level = age > incomplete_timeout.count() ? Status::STALE : Status::WARN;
    status.message = age > incomplete_timeout.count() ?
      "Initialization result missing; process may have stopped or initialization is still blocked" :
      "Initialization started; awaiting result";
  } else {
    throw std::runtime_error("Unexpected phase in startup record");
  }
  return status;
}
}  // namespace dynamixel_hardware_interface::diagnostics
