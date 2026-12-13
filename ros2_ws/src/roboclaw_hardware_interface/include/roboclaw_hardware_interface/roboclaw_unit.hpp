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

#ifndef ROBOCLAW_HARDWARE_INTERFACE__ROBOCLAW_UNIT_HPP_
#define ROBOCLAW_HARDWARE_INTERFACE__ROBOCLAW_UNIT_HPP_

#include <map>
#include <string>
#include <roboclaw_serial/command.hpp>
#include <roboclaw_serial/interface.hpp>

#include "roboclaw_hardware_interface/motor_joint.hpp"

namespace roboclaw_hardware_interface
{

class RoboClawUnit
{
public:
  std::array<MotorJoint::SharedPtr, 2> joints;

  RoboClawUnit(
    roboclaw_serial::Interface::SharedPtr interface, uint8_t address, MotorJoint::SharedPtr m1,
    MotorJoint::SharedPtr m2);

  // Read the encoder counts from the roboclaw and update position state
  void read();

  // Convert the commands to RoboClaw requests and write them. BILLEE: active = false (the
  // hardware isn't ACTIVE) sends nothing to position-mode channels: they keep holding their last
  // target. Velocity and duty channels get whatever the caller left in their commands.
  void write(bool active = true);

  // BILLEE: read each channel's PID settings and disable every channel whose closed-loop
  // commands can't move the motor (QPPS 0; velocity: P, I and D all 0; position: P 0). Returns
  // one line per disabled channel (empty: all fine). Motion Studio's auto-tune sets them; they're
  // in the unit's EEPROM. Throws on a serial error (the caller disables the whole unit).
  std::string checkSettings();

  // BILLEE: disable (enabled = false) or re-enable every channel of this unit.
  void setEnabled(bool enabled);

  // BILLEE: on activation, position-mode channels hold where they are (sent on the next write).
  void holdPositions();

  // BILLEE: for log messages, e.g. "RoboClaw 128"
  std::string name() const {return "RoboClaw " + std::to_string(address_);}

private:
  roboclaw_serial::Interface::SharedPtr interface_;
  const uint8_t address_;

  // RoboClaw serial driver messages
  roboclaw_serial::DriveM1M2WithSignedSpeed tick_rate_command_;
  // BILLEE: per-channel commands, for a unit with a duty output (or only one motor)
  roboclaw_serial::DriveM1WithSignedSpeed m1_speed_command_;
  roboclaw_serial::DriveM2WithSignedSpeed m2_speed_command_;
  roboclaw_serial::DriveM1WithSignedDuty m1_duty_command_;
  roboclaw_serial::DriveM2WithSignedDuty m2_duty_command_;
  roboclaw_serial::DriveM1SpeedAccelDecelPosition m1_position_command_;
  roboclaw_serial::DriveM2SpeedAccelDecelPosition m2_position_command_;

  void writeChannel(int index, bool active);
  roboclaw_serial::EncoderCounters encoder_state_;
};
}  // namespace roboclaw_hardware_interface

#endif  // ROBOCLAW_HARDWARE_INTERFACE__ROBOCLAW_UNIT_HPP_
