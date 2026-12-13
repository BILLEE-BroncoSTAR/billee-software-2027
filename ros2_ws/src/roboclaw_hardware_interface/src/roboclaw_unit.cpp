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

#include "roboclaw_hardware_interface/roboclaw_unit.hpp"

#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <roboclaw_serial/command.hpp>
#include <roboclaw_serial/interface.hpp>

#include "roboclaw_hardware_interface/motor_joint.hpp"

namespace roboclaw_hardware_interface
{

RoboClawUnit::RoboClawUnit(
  roboclaw_serial::Interface::SharedPtr interface, uint8_t address, MotorJoint::SharedPtr m1,
  MotorJoint::SharedPtr m2)
: address_(address)
{
  // Copy the pointer to the roboclaw interface
  interface_ = interface;

  // Set motor joint configurations
  joints[0] = m1;
  joints[1] = m2;
}

// Read the encoder counts from the roboclaw and update position state
void RoboClawUnit::read()
{
  // Read and update position
  interface_->read(encoder_state_, address_);

  // Get constant references to fields in the encoder counts message
  const auto & [m1_ticks, m2_ticks] = encoder_state_.fields;

  // Convert tick counts to position states for each motor (a duty output has no encoder)
  if (joints[0] && !joints[0]->isDutyOutput()) {
    joints[0]->setPositionState(m1_ticks);
  }
  if (joints[1] && !joints[1]->isDutyOutput()) {
    joints[1]->setPositionState(m2_ticks);
  }
}

// Write the requests for every configured channel
void RoboClawUnit::write(bool active)
{
  // Two velocity-mode motors keep upstream's single combined speed command (one message per
  // cycle). BILLEE: anything else (a duty output, a position-mode motor, a unit with only one
  // channel configured) gets one command per channel.
  const bool both_velocity = joints[0] && joints[1] &&
    joints[0]->mode() == ControlMode::Velocity && joints[1]->mode() == ControlMode::Velocity &&
    !joints[0]->isDisabled() && !joints[1]->isDisabled();
  if (both_velocity) {
    auto & [m1_speed, m2_speed] = tick_rate_command_.fields;
    m1_speed = joints[0]->getTickRateCommand();
    m2_speed = joints[1]->getTickRateCommand();
    interface_->write(tick_rate_command_, address_);
    return;
  }
  writeChannel(0, active);
  writeChannel(1, active);
}

void RoboClawUnit::writeChannel(int index, bool active)
{
  const auto & joint = joints[index];
  if (!joint || joint->isDisabled()) {
    return;
  }
  switch (joint->mode()) {
    case ControlMode::Duty:
      if (index == 0) {
        std::get<0>(m1_duty_command_.fields) = joint->getDutyCommand();
        interface_->write(m1_duty_command_, address_);
      } else {
        std::get<0>(m2_duty_command_.fields) = joint->getDutyCommand();
        interface_->write(m2_duty_command_, address_);
      }
      joint->setDutyState();
      break;
    case ControlMode::Velocity:
      if (index == 0) {
        std::get<0>(m1_speed_command_.fields) = joint->getTickRateCommand();
        interface_->write(m1_speed_command_, address_);
      } else {
        std::get<0>(m2_speed_command_.fields) = joint->getTickRateCommand();
        interface_->write(m2_speed_command_, address_);
      }
      break;
    case ControlMode::Position: {
        if (!active) {
          break;  // keep holding the last target
        }
        const auto target = joint->getPositionTargetToSend();
        if (!target) {
          break;  // no target yet, or unchanged
        }
        const uint32_t accel = joint->getPositionAccelCounts();
        const uint32_t speed = joint->getPositionSpeedCounts();
        const uint8_t now = 1;  // stop the current move, run this one
        if (index == 0) {
          m1_position_command_.fields = {accel, speed, accel, *target, now};
          interface_->write(m1_position_command_, address_);
        } else {
          m2_position_command_.fields = {accel, speed, accel, *target, now};
          interface_->write(m2_position_command_, address_);
        }
        joint->markPositionTargetSent(*target);  // only after the RoboClaw acknowledged it
        break;
      }
  }
}

std::string RoboClawUnit::checkSettings()
{
  std::string problems;
  for (int index = 0; index < 2; ++index) {
    const auto & joint = joints[index];
    if (!joint || joint->isDutyOutput()) {
      continue;
    }
    const std::string channel = name() + " M" + std::to_string(index + 1) + " (" + joint->name +
      ")";
    const auto [vp, vi, vd, qpps] = index == 0 ?
      interface_->read<roboclaw_serial::ReadVelocityPIDM1>(address_) :
      interface_->read<roboclaw_serial::ReadVelocityPIDM2>(address_);
    std::string why;
    if (qpps == 0) {
      why = "QPPS is 0";
    }
    if (joint->isPositionMode()) {
      const auto pid = index == 0 ?
        interface_->read<roboclaw_serial::ReadPositionPIDM1>(address_) :
        interface_->read<roboclaw_serial::ReadPositionPIDM2>(address_);
      if (std::get<0>(pid) == 0) {
        why += std::string(why.empty() ? "" : ", ") + "position P is 0 (position PID not tuned)";
      }
      // MinPos/MaxPos: absolute encoder counts. A channel outside them would be driven into the
      // range by its first (hold) command: possibly a long way, so it isn't commanded at all.
      const int32_t min_pos = std::get<5>(pid), max_pos = std::get<6>(pid);
      joint->setPositionRange(min_pos, max_pos);
      const int32_t count = joint->encoderCount();
      if ((min_pos != 0 || max_pos != 0) && (count < min_pos || count > max_pos)) {
        why += std::string(why.empty() ? "" : ", ") + "encoder at " + std::to_string(count) +
          " is outside its MinPos/MaxPos " + std::to_string(min_pos) + " .. " +
          std::to_string(max_pos) + " (set them around the joint's travel, or move/reset it)";
      }
    } else if (vp == 0 && vi == 0 && vd == 0) {
      why += std::string(why.empty() ? "" : ", ") +
        "velocity P, I and D are 0 (velocity PID not tuned)";
    }
    joint->setDisabled(!why.empty());
    if (!why.empty()) {
      problems += (problems.empty() ? "" : "\n") + channel + ": " + why;
    }
  }
  return problems;
}

void RoboClawUnit::setEnabled(bool enabled)
{
  for (auto & joint : joints) {
    if (joint) {
      joint->setDisabled(!enabled);
    }
  }
}

void RoboClawUnit::holdPositions()
{
  for (auto & joint : joints) {
    if (joint && joint->isPositionMode()) {
      joint->holdCurrentPosition();
    }
  }
}
}  // namespace roboclaw_hardware_interface
