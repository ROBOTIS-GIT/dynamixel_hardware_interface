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
// Authors: Wonho Yun, Woojin Wie

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__OPTIMIZED_PORT_RECOVERY_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__OPTIMIZED_PORT_RECOVERY_HPP_

#include <memory>
#include "dynamixel_hardware_interface/diagnostics/optimized_hold.hpp"

namespace dynamixel_hardware_interface
{
// Only eligible writes advance the per-port countdown.
class OptimizedPortRecovery
{
public:
  void observe(const std::shared_ptr<diagnostics::OptimizedHoldWarnings> & warnings)
  {
    warnings_ = warnings;
  }

  void failure(diagnostics::HoldCause cause, int sdk_result) noexcept
  {
    if (failed_in_streak_ == 0) {
      failed_in_streak_ = 1;
      return;
    }
    retry_on_opportunity_ = diagnostics::kOptimizedHoldWrites + 1;
    if (warnings_) {warnings_->record(failed_in_streak_ == 1, cause, sdk_result);}
    failed_in_streak_ = 2;
  }

  void success() noexcept
  {
    failed_in_streak_ = 0;
    retry_on_opportunity_ = 0;
  }

  // Pipeline priming starts a new failure streak but preserves any outstanding hold.
  void resetEpoch() noexcept {failed_in_streak_ = 0;}
  bool awaitingRecovery() const noexcept {return failed_in_streak_ != 0;}
  bool waitingToRetry() const noexcept {return retry_on_opportunity_ != 0;}

  // A busy port does not count as a send opportunity.
  bool withholdWrite(bool port_busy) noexcept
  {
    if (!waitingToRetry()) {return false;}
    if (port_busy) {return true;}
    return --retry_on_opportunity_ != 0;
  }

private:
  std::shared_ptr<diagnostics::OptimizedHoldWarnings> warnings_;
  unsigned retry_on_opportunity_{0};
  unsigned failed_in_streak_{0};
};
}  // namespace dynamixel_hardware_interface

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__DYNAMIXEL__OPTIMIZED_PORT_RECOVERY_HPP_
