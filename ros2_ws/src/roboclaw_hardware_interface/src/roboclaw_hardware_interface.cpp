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

#include "roboclaw_hardware_interface/roboclaw_hardware_interface.hpp"

#include <algorithm>
#include <iostream>
#include <roboclaw_serial/device.hpp>

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/logging.hpp"

namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("RoboClawHardwareInterface");
}  // namespace

namespace roboclaw_hardware_interface
{

CallbackReturn RoboClawHardwareInterface::on_init(const HardwareInfo & hardware_info)
{
  // BILLEE: upstream skipped the base on_init, so info_ (and the component's
  // name) was never stored. The resource manager then logged it as hardware ''
  // and `ros2 control set_hardware_component_state` couldn't address it.
  if (SystemInterface::on_init(hardware_info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  // Validate serial port parameter
  std::string serial_port;
  try {
    serial_port = hardware_info.hardware_parameters.at("serial_port");
  } catch (const std::out_of_range &) {
    std::cerr << "Serial port must be defined as a hardware parameters." << std::endl;
    return CallbackReturn::ERROR;
  }

  // BILLEE: optional baud_rate param. Must match Motion Studio's packet serial
  // baud on a real UART; ignored by USB ports.
  int baud_rate = roboclaw_serial::SerialDevice::kDefaultBaudRate;
  if (hardware_info.hardware_parameters.count("baud_rate")) {
    try {
      baud_rate = std::stoi(hardware_info.hardware_parameters.at("baud_rate"));
    } catch (const std::exception &) {
      RCLCPP_FATAL(kLogger, "baud_rate must be an integer");
      return CallbackReturn::ERROR;
    }
  }

  // Try to establish a connection to the roboclaw
  try {
    // Read the serial port from hardware parameters
    auto device = std::make_shared<roboclaw_serial::SerialDevice>(serial_port, baud_rate);
    if (!device->connected()) {
      // BILLEE: upstream carried on with a closed port and failed on first use.
      RCLCPP_FATAL(kLogger, "could not open serial port '%s'", serial_port.c_str());
      return CallbackReturn::FAILURE;
    }
    interface_ = std::make_shared<roboclaw_serial::Interface>(device);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(kLogger, "serial port '%s': %s", serial_port.c_str(), e.what());
    return CallbackReturn::FAILURE;
  }
  RCLCPP_INFO(kLogger, "opened '%s' at %d baud", serial_port.c_str(), baud_rate);

  // Validate parameters describing roboclaw joint configurations
  RoboClawConfiguration config;
  try {
    config = parse_roboclaw_configuration(hardware_info);
  } catch (const std::runtime_error & e) {
    std::cerr << e.what() << std::endl;
    return CallbackReturn::ERROR;
  }

  // Initialize each roboclaw unit from validated configuration
  for (auto & [roboclaw_address, joints] : config) {
    roboclaw_units_.push_back(
      RoboClawUnit(interface_, roboclaw_address, joints["M1"], joints["M2"]));
  }

  return CallbackReturn::SUCCESS;
}

std::vector<StateInterface> RoboClawHardwareInterface::export_state_interfaces()
{
  std::vector<StateInterface> state_interfaces;
  for (auto roboclaw : roboclaw_units_) {
    for (auto & joint : roboclaw.joints) {
      if (joint) {
        state_interfaces.emplace_back(
          joint->name, joint->stateInterfaceName(), joint->getStatePtr());
      }
    }
  }
  return state_interfaces;
}

std::vector<CommandInterface> RoboClawHardwareInterface::export_command_interfaces()
{
  std::vector<CommandInterface> command_interfaces;
  for (auto roboclaw : roboclaw_units_) {
    for (auto & joint : roboclaw.joints) {
      if (joint) {
        command_interfaces.emplace_back(
          joint->name, joint->commandInterfaceName(), joint->getCommandPtr());
      }
    }
  }
  return command_interfaces;
}

// BILLEE: upstream let serial exceptions escape read()/write(), which
// terminates ros2_control_node (and every other hardware system in it). Now a
// failed cycle is logged and skipped; only kMaxConsecutiveErrors failures in a
// row report ERROR, which makes controller_manager deactivate this hardware.
// Each unit is tried separately, so one bad unit doesn't starve the others.
return_type RoboClawHardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  // BILLEE: Humble keeps calling write() on INACTIVE hardware, with whatever
  // the (possibly still active) controller left in the command interfaces.
  // Never drive the motors unless this hardware is ACTIVE.
  if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    for (auto & roboclaw : roboclaw_units_) {
      for (auto & joint : roboclaw.joints) {
        if (joint) {
          joint->zeroCommand();
        }
      }
    }
  }

  const bool active = get_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  bool ok = true;
  for (auto & roboclaw : roboclaw_units_) {
    try {
      roboclaw.write(active);
    } catch (const std::exception & e) {
      ok = false;
      RCLCPP_WARN(kLogger, "write to %s failed: %s", roboclaw.name().c_str(), e.what());
    }
  }
  return count_errors(ok, write_errors_, "write");
}

return_type RoboClawHardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  bool ok = true;
  for (auto & roboclaw : roboclaw_units_) {
    try {
      roboclaw.read();
    } catch (const std::exception & e) {
      ok = false;
      RCLCPP_WARN(kLogger, "read from %s failed: %s", roboclaw.name().c_str(), e.what());
    }
  }
  return count_errors(ok, read_errors_, "read");
}

return_type RoboClawHardwareInterface::count_errors(bool ok, int & counter, const char * what)
{
  if (ok) {
    counter = 0;
    return return_type::OK;
  }
  if (++counter < kMaxConsecutiveErrors) {
    return return_type::OK;  // skip this cycle, keep going
  }
  RCLCPP_ERROR(
    kLogger, "%d consecutive %s failures; reporting hardware ERROR", counter, what);
  return return_type::ERROR;
}

// BILLEE: before anything moves, check every unit answers and has the PID settings its
// channels need (an untuned channel acknowledges every command and never moves: the failure
// this check makes visible), then make position-mode channels hold where they are.
// A channel that fails is disabled (never commanded) with an ERROR naming it; activation still
// succeeds, because Humble's ros2_control_node aborts when a component fails to activate at
// startup, which would take the arm's CAN axes down with it.
CallbackReturn RoboClawHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
{
  for (auto & roboclaw : roboclaw_units_) {
    roboclaw.setEnabled(true);
    try {
      roboclaw.read();
      const std::string problems = roboclaw.checkSettings();
      if (!problems.empty()) {
        RCLCPP_ERROR(
          kLogger, "disabled, these channels won't be commanded:\n%s\nFix them in Motion "
          "Studio, write the settings to the unit's EEPROM, then restart the arm.",
          problems.c_str());
      }
    } catch (const std::exception & e) {
      roboclaw.setEnabled(false);
      RCLCPP_ERROR(
        kLogger, "%s disabled (not answering at activation: %s); its channels won't be "
        "commanded. Restart the arm once it answers.", roboclaw.name().c_str(), e.what());
      continue;
    }
    roboclaw.holdPositions();
  }
  read_errors_ = write_errors_ = 0;
  return CallbackReturn::SUCCESS;
}

// BILLEE: stop the motors when the hardware is deactivated / shut down.
// Upstream left the last speed command running on the RoboClaws (until their
// own serial timeout, if one is configured).
CallbackReturn RoboClawHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & roboclaw : roboclaw_units_) {
    for (auto & joint : roboclaw.joints) {
      if (joint) {
        joint->zeroCommand();  // motors stop, duty outputs release, position channels hold
      }
    }
    try {
      roboclaw.write(true);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        kLogger, "could not send zero speed to %s on deactivate: %s",
        roboclaw.name().c_str(), e.what());
    }
  }
  return CallbackReturn::SUCCESS;
}

RoboClawConfiguration RoboClawHardwareInterface::parse_roboclaw_configuration(
  const HardwareInfo & hardware_info)
{
  // Define the configuration map
  RoboClawConfiguration roboclaw_config;

  // Loop over all motors and associate them with their respective roboclaws
  for (auto joint : hardware_info.joints) {
    // A motor: velocity command + position state (encoder). BILLEE: or a position command
    // (the RoboClaw's position PID) + position state; or a duty output (e.g. a solenoid): duty
    // command + duty state, no encoder.
    const bool one_each = joint.command_interfaces.size() == 1 &&
      joint.state_interfaces.size() == 1;
    const std::string command = one_each ? joint.command_interfaces[0].name : "";
    const std::string state = one_each ? joint.state_interfaces[0].name : "";
    ControlMode mode;
    if ((command == "velocity" || command == "position") && state == "position") {
      mode = command == "position" ? ControlMode::Position : ControlMode::Velocity;
    } else if (command == "duty" && state == "duty") {
      mode = ControlMode::Duty;
    } else {
      throw std::runtime_error(
              "Invalid interfaces for " + joint.name +
              ": a motor has one velocity or position command and one position state, a duty "
              "output one duty command and one duty state.");
    }
    const bool motor = mode != ControlMode::Duty;

    // Capture and validate parameters
    uint8_t roboclaw_address;
    try {
      roboclaw_address = static_cast<uint8_t>(stoi(joint.parameters.at("address")));

      if (roboclaw_address < 0x80 || roboclaw_address > 0x87) {
        throw std::runtime_error(joint.name + ": Addresses must be in the range [128:135]");
      }
    } catch (const std::invalid_argument & e) {
      std::cerr << e.what() << std::endl;
      throw std::runtime_error(joint.name + ": Address must be an integer.");
    } catch (const std::exception & e) {
      std::cerr << e.what() << std::endl;
      throw std::runtime_error("Problem looking up address and converting to uint8_t");
    }

    // Get the tick count per wheel rotation value (motors only: a duty output has no encoder)
    int qppr = 1;
    if (motor) {
      try {
        qppr = stoi(joint.parameters.at("qppr"));
      } catch (const std::out_of_range &) {
        throw std::runtime_error("qppr is not set for " + joint.name);
      } catch (const std::invalid_argument &) {
        throw std::runtime_error("qppr is not numeric for " + joint.name);
      }
    }

    // Get the type of motor from joint parameters
    std::string motor_type;
    try {
      motor_type = joint.parameters.at("motor_type");
    } catch (const std::out_of_range &) {
      throw std::runtime_error(
              "Motor type not set for " + joint.name + ". It must be either M1 or M2.");
    }

    // Ensure that the motor type is valid
    if (motor_type != "M1" && motor_type != "M2") {
      throw std::runtime_error(
              "Motor type for " + joint.name + " must be either M1 or M2 (" + motor_type +
              " provided).");
    }

    // BILLEE: optional max_velocity (rad/s): velocity commands are clamped to it. Position
    // mode: required, the speed of each move; max_acceleration (rad/s²) too, its accel/decel.
    auto number_param = [&joint](const std::string & key) -> double {
        const auto it = joint.parameters.find(key);
        if (it == joint.parameters.end()) {
          return 0.0;
        }
        try {
          return std::stod(it->second);
        } catch (const std::exception &) {
          throw std::runtime_error(key + " is not numeric for " + joint.name);
        }
      };
    const double max_velocity = number_param("max_velocity");
    const double max_acceleration = number_param("max_acceleration");
    if (mode == ControlMode::Position && (max_velocity <= 0.0 || max_acceleration <= 0.0)) {
      throw std::runtime_error(
              joint.name + ": a position-mode joint needs max_velocity (rad/s) and "
              "max_acceleration (rad/s^2) parameters > 0");
    }

    std::optional<int> limit_switch_pin;
    const auto limit_switch = joint.parameters.find("limit_switch");
    if (limit_switch != joint.parameters.end()) {
      try {
        size_t parsed = 0;
        const int pin = std::stoi(limit_switch->second, &parsed);
        if (parsed != limit_switch->second.size() || pin < 0) {
          throw std::invalid_argument("invalid limit switch pin");
        }
        limit_switch_pin = pin;
      } catch (const std::exception &) {
        throw std::runtime_error(
                "limit_switch must be a non-negative integer GPIO ID for " + joint.name);
      }
    }

    // Ensure that a key exists for this address, otherwise initialize default values
    roboclaw_config.emplace(
      roboclaw_address,
      std::map<std::string, MotorJoint::SharedPtr>({{"M1", nullptr}, {"M2", nullptr}}));

    // Ensure that this motor has not already been configured
    if (!roboclaw_config[roboclaw_address][motor_type]) {
      // Set configuration parameters for this motor
      roboclaw_config[roboclaw_address][motor_type] =
        std::make_shared<MotorJoint>(
        joint.name, qppr, limit_switch_pin, mode, max_velocity, max_acceleration);
    } else {
      throw std::runtime_error(
              "Bad motor type " + motor_type + " specified for joint " + joint.name);
    }
  }

  return roboclaw_config;
}

}  // namespace roboclaw_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  roboclaw_hardware_interface::RoboClawHardwareInterface, hardware_interface::SystemInterface);
