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

#ifndef ROBOCLAW_HARDWARE_INTERFACE__MOTOR_JOINT_HPP_
#define ROBOCLAW_HARDWARE_INTERFACE__MOTOR_JOINT_HPP_

#include <math.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "roboclaw_hardware_interface/limit_switch.hpp"

namespace roboclaw_hardware_interface
{
// BILLEE: how a channel is commanded. Velocity (upstream): the RoboClaw's velocity PID, speed
// commands. Position: the RoboClaw's position PID, commands 65/66 (move to a target count and
// hold it). Duty: open-loop signed duty, no encoder (e.g. a solenoid).
enum class ControlMode {Velocity, Position, Duty};

class MotorJoint
{
private:
  // The radians of rotation per tick
  const double ticks_per_radian_;

  // Desired velocity of the wheel in radians per second
  double velocity_command_ = 0;

  // BILLEE: |velocity command| is clamped to this (rad/s; <= 0 = no limit). Keeps a 12 V motor
  // on a higher-voltage battery at or under its rated speed whatever a controller sends. In
  // position mode it is the speed of each move (required > 0).
  const double max_velocity_;

  const ControlMode mode_;

  // BILLEE: duty-output channel (e.g. a solenoid on M2): no encoder, commanded by duty in
  // [-1, 1] (sent as signed duty -32767..32767). Its state mirrors the command.
  double duty_command_ = 0;
  double duty_state_ = 0;

  // BILLEE: position mode. Target in rad; the acceleration/deceleration of each move (rad/s²);
  // the last target sent, so an unchanged target isn't sent again every cycle.
  double position_command_ = 0;
  const double max_acceleration_;
  std::optional<int32_t> last_sent_target_;

  // Position of the wheel in radians
  double position_state_ = 0;

  // Store the prior encoder count for updating position state
  int32_t prior_encoder_count_ = 0;
  bool initialized_encoder_count_ = false;

  // BILLEE: set on activation when the channel can't work (PID not tuned, unit not answering):
  // it is never commanded, so the rest of the arm keeps running.
  bool disabled_ = false;

  // BILLEE: position mode. The RoboClaw's MinPos/MaxPos (encoder counts, read at activation);
  // targets are clamped into it. Both 0 (the factory default) = no range.
  std::optional<std::pair<int32_t, int32_t>> position_range_;

  // Optional Jetson GPIO limit switch configured for this hardware joint.
  std::unique_ptr<LimitSwitch> limit_switch_;

  // |value (rad-based)| in encoder counts, at least 1 (a RoboClaw move needs a nonzero rate).
  uint32_t toCountsUnsigned(double value) const;

public:
  typedef std::shared_ptr<MotorJoint> SharedPtr;

  // Name of the parent joint
  const std::string name;

  // Constructor. qppr: encoder counts per joint rev (signed: the sign is the direction); unused
  // by a duty output.
  MotorJoint(
    const std::string joint_name, const int32_t qppr,
    std::optional<int> limit_switch_pin = std::nullopt,
    ControlMode mode = ControlMode::Velocity, double max_velocity = 0.0,
    double max_acceleration = 0.0);

  ControlMode mode() const {return mode_;}
  bool isDisabled() const {return disabled_;}
  void setPositionRange(int32_t min_counts, int32_t max_counts);
  // The last encoder count read (valid once hasPosition()).
  int32_t encoderCount() const {return prior_encoder_count_;}
  void setDisabled(bool disabled) {disabled_ = disabled;}
  // BILLEE: true for a duty-output channel (command "duty").
  bool isDutyOutput() const {return mode_ == ControlMode::Duty;}
  bool isPositionMode() const {return mode_ == ControlMode::Position;}

  // BILLEE: the duty command as the RoboClaw's signed 16-bit duty, clamped to [-1, 1].
  int16_t getDutyCommand() const;

  // BILLEE: stop. Velocity: zero speed. Duty: release. Position: hold where it is now (the
  // target becomes the measured position, once the encoder has been read).
  void zeroCommand();

  // BILLEE: called after a duty command was sent, so the state reports what's applied.
  void setDutyState() {duty_state_ = duty_command_;}

  // Return the tick rate required to execute the current velocity command
  int32_t getTickRateCommand() const;

  // BILLEE: position mode. The target in encoder counts, or nothing if there is no valid target
  // yet (NaN command, encoder not read yet) or it equals the last one sent.
  std::optional<int32_t> getPositionTargetToSend() const;
  void markPositionTargetSent(int32_t target) {last_sent_target_ = target;}
  // Speed (counts/s) and acceleration (counts/s²) of each position move.
  uint32_t getPositionSpeedCounts() const {return toCountsUnsigned(max_velocity_);}
  uint32_t getPositionAccelCounts() const {return toCountsUnsigned(max_acceleration_);}
  // On activation: hold the current position and send it again even if it was sent before.
  void holdCurrentPosition();

  // Set the position given the current wheel encoder count. Velocity mode: relative to the
  // first reading (upstream). Position mode: absolute, count / counts-per-rad, so it matches the
  // RoboClaw's own position (and its MinPos/MaxPos) and survives a restart of ROS.
  void setPositionState(const int32_t & encoder_count);
  bool hasPosition() const {return initialized_encoder_count_;}

  // Accessor methods to enable ros2_control to access joint interface pointers
  inline double * getPositionStatePtr() {return &position_state_;}
  inline double * getVelocityCommandPtr() {return &velocity_command_;}
  inline double * getDutyCommandPtr() {return &duty_command_;}
  inline double * getDutyStatePtr() {return &duty_state_;}
  // The interfaces ros2_control sees: "velocity"/"position" (velocity mode),
  // "position"/"position" (position mode), "duty"/"duty" (duty output).
  inline const char * commandInterfaceName() const
  {
    return mode_ == ControlMode::Duty ? "duty" :
           (mode_ == ControlMode::Position ? "position" : "velocity");
  }
  inline const char * stateInterfaceName() const
  {
    return mode_ == ControlMode::Duty ? "duty" : "position";
  }
  inline double * getCommandPtr()
  {
    return mode_ == ControlMode::Duty ? &duty_command_ :
           (mode_ == ControlMode::Position ? &position_command_ : &velocity_command_);
  }
  inline double * getStatePtr()
  {
    return mode_ == ControlMode::Duty ? &duty_state_ : &position_state_;
  }
  const LimitSwitch * getLimitSwitch() const {return limit_switch_.get();}
};
}  // namespace roboclaw_hardware_interface

#endif  // ROBOCLAW_HARDWARE_INTERFACE__MOTOR_JOINT_HPP_
