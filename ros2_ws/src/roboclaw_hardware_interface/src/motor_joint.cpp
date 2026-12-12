// Copyright (c) 2023 Eric Cox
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

#include "roboclaw_hardware_interface/motor_joint.hpp"

#include <cmath>
#include <limits>

namespace roboclaw_hardware_interface
{

MotorJoint::MotorJoint(
  const std::string joint_name, const int32_t qppr, std::optional<int> limit_switch_pin,
  ControlMode mode, double max_velocity, double max_acceleration)
: ticks_per_radian_(static_cast<double>(qppr) * 0.5 * M_1_PI), max_velocity_(max_velocity),
  mode_(mode), max_acceleration_(max_acceleration), name(joint_name)
{
  if (limit_switch_pin) {
    limit_switch_ = std::make_unique<LimitSwitch>(*limit_switch_pin);
  }
}

int16_t MotorJoint::getDutyCommand() const
{
  double duty = duty_command_;
  if (!(duty == duty)) {  // NaN: no controller has claimed it yet
    duty = 0.0;
  }
  duty = duty < -1.0 ? -1.0 : (duty > 1.0 ? 1.0 : duty);
  return static_cast<int16_t>(duty * 32767.0);
}

void MotorJoint::zeroCommand()
{
  velocity_command_ = 0;
  duty_command_ = 0;
  if (mode_ == ControlMode::Position && initialized_encoder_count_) {
    position_command_ = position_state_;
  }
}

int32_t MotorJoint::getTickRateCommand() const
{
  double velocity = velocity_command_;
  if (!(velocity == velocity)) {  // NaN: no controller has claimed it yet
    velocity = 0.0;
  }
  if (max_velocity_ > 0.0) {
    velocity = velocity < -max_velocity_ ? -max_velocity_ :
      (velocity > max_velocity_ ? max_velocity_ : velocity);
  }
  return static_cast<int32_t>(velocity * ticks_per_radian_);
}

uint32_t MotorJoint::toCountsUnsigned(double value) const
{
  const double counts = std::fabs(value * ticks_per_radian_);
  if (!(counts == counts) || counts < 1.0) {
    return 1;
  }
  return counts > 4.0e9 ? 4000000000u : static_cast<uint32_t>(std::lround(counts));
}

std::optional<int32_t> MotorJoint::getPositionTargetToSend() const
{
  if (mode_ != ControlMode::Position || !initialized_encoder_count_) {
    return std::nullopt;  // never send a target before the joint's real position is known
  }
  const double counts = position_command_ * ticks_per_radian_;
  if (!(counts == counts)) {
    return std::nullopt;  // NaN: no controller has claimed it yet
  }
  constexpr double lo = std::numeric_limits<int32_t>::min();
  constexpr double hi = std::numeric_limits<int32_t>::max();
  const double clamped = counts < lo ? lo : (counts > hi ? hi : counts);
  auto target = static_cast<int32_t>(std::llround(clamped));
  if (position_range_) {
    target = target < position_range_->first ? position_range_->first :
      (target > position_range_->second ? position_range_->second : target);
  }
  if (last_sent_target_ && *last_sent_target_ == target) {
    return std::nullopt;
  }
  return target;
}

void MotorJoint::setPositionRange(int32_t min_counts, int32_t max_counts)
{
  if (min_counts == 0 && max_counts == 0) {
    position_range_.reset();
  } else {
    position_range_ = std::make_pair(min_counts, max_counts);
  }
}

void MotorJoint::holdCurrentPosition()
{
  last_sent_target_.reset();
  if (initialized_encoder_count_) {
    position_command_ = position_state_;
  }
}

// Set the position given the current wheel encoder count
void MotorJoint::setPositionState(const int32_t & encoder_count)
{
  if (mode_ == ControlMode::Position) {
    // BILLEE: absolute, like the RoboClaw's own target positions.
    position_state_ = static_cast<double>(encoder_count) / ticks_per_radian_;
  } else if (initialized_encoder_count_) {
    // Update the joint angle
    position_state_ +=
      static_cast<double>(encoder_count - prior_encoder_count_) / ticks_per_radian_;
  }
  initialized_encoder_count_ = true;
  // Store the prior encoder count for next time
  prior_encoder_count_ = encoder_count;
}
}  // namespace roboclaw_hardware_interface
