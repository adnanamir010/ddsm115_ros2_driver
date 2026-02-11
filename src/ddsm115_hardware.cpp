// Copyright (c) 2025 Adnan Amir / RENA Labs
// Licensed under the MIT License. See LICENSE file in the project root.

#include "ddsm115_ros2_driver/ddsm115_hardware.hpp"

#include <cmath>
#include <iostream>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ddsm115_ros2_driver
{

static constexpr double kRpmToRadPerSec = 2.0 * M_PI / 60.0;
static constexpr double kRadPerSecToRpm = 60.0 / (2.0 * M_PI);
static constexpr int kMaxRpm = 200;
static constexpr int kRawPosRange = 32768;  // 0-32767
static constexpr int kRawPosHalf = 16384;   // half range for wrap detection

CallbackReturn DDSM115Hardware::on_init(const HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  // --- Parse hardware-level parameters ---
  try {
    port_ = info.hardware_parameters.at("port");
  } catch (const std::out_of_range &) {
    RCLCPP_ERROR(rclcpp::get_logger("DDSM115Hardware"), "'port' parameter is required");
    return CallbackReturn::ERROR;
  }

  if (info.hardware_parameters.count("baudrate")) {
    baudrate_ = std::stoi(info.hardware_parameters.at("baudrate"));
  }
  if (info.hardware_parameters.count("heartbeat_ms")) {
    heartbeat_ms_ = std::stoi(info.hardware_parameters.at("heartbeat_ms"));
  }
  if (info.hardware_parameters.count("acceleration")) {
    acceleration_ = std::stoi(info.hardware_parameters.at("acceleration"));
  }
  if (info.hardware_parameters.count("overtemp_threshold")) {
    overtemp_threshold_ = std::stod(info.hardware_parameters.at("overtemp_threshold"));
  }

  // --- Parse per-joint parameters ---
  if (info.joints.size() != 4) {
    RCLCPP_ERROR(
      rclcpp::get_logger("DDSM115Hardware"),
      "Expected 4 joints, got %zu", info.joints.size());
    return CallbackReturn::ERROR;
  }

  wheels_.resize(4);
  for (size_t i = 0; i < info.joints.size(); ++i) {
    const auto & joint = info.joints[i];
    auto & wheel = wheels_[i];
    wheel.name = joint.name;

    // Validate interfaces
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("DDSM115Hardware"),
        "Joint '%s' must have exactly one velocity command interface", joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() < 2) {
      RCLCPP_ERROR(
        rclcpp::get_logger("DDSM115Hardware"),
        "Joint '%s' must have at least 2 state interfaces (position, velocity)",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    // Parse motor_id
    try {
      wheel.motor_id = std::stoi(joint.parameters.at("motor_id"));
    } catch (const std::exception &) {
      RCLCPP_ERROR(
        rclcpp::get_logger("DDSM115Hardware"),
        "Joint '%s': 'motor_id' parameter is required and must be an integer",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    // Parse direction (optional, default +1)
    if (joint.parameters.count("direction")) {
      wheel.direction = std::stoi(joint.parameters.at("direction"));
      if (wheel.direction != 1 && wheel.direction != -1) {
        RCLCPP_ERROR(
          rclcpp::get_logger("DDSM115Hardware"),
          "Joint '%s': 'direction' must be 1 or -1", joint.name.c_str());
        return CallbackReturn::ERROR;
      }
    }

    RCLCPP_INFO(
      rclcpp::get_logger("DDSM115Hardware"),
      "Joint '%s': motor_id=%d, direction=%d",
      wheel.name.c_str(), wheel.motor_id, wheel.direction);
  }

  RCLCPP_INFO(
    rclcpp::get_logger("DDSM115Hardware"),
    "Initialized: port=%s, baudrate=%d, heartbeat=%dms, accel=%d",
    port_.c_str(), baudrate_, heartbeat_ms_, acceleration_);

  return CallbackReturn::SUCCESS;
}

CallbackReturn DDSM115Hardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DDSM115Hardware"), "Configuring: opening %s", port_.c_str());

  serial_ = std::make_unique<DDSM115Serial>(port_, baudrate_);
  if (!serial_->open()) {
    RCLCPP_ERROR(rclcpp::get_logger("DDSM115Hardware"), "Failed to open serial port %s", port_.c_str());
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("DDSM115Hardware"), "Serial port opened");
  return CallbackReturn::SUCCESS;
}

CallbackReturn DDSM115Hardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DDSM115Hardware"), "Cleaning up: closing serial port");

  if (serial_) {
    serial_->close();
    serial_.reset();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn DDSM115Hardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DDSM115Hardware"), "Activating: initializing motors");

  if (!serial_ || !serial_->is_open()) {
    RCLCPP_ERROR(rclcpp::get_logger("DDSM115Hardware"), "Serial port not open");
    return CallbackReturn::ERROR;
  }

  // Set motor type (DDSM115)
  if (!serial_->set_motor_type(115)) {
    RCLCPP_ERROR(rclcpp::get_logger("DDSM115Hardware"), "Failed to set motor type");
    return CallbackReturn::ERROR;
  }

  // Configure heartbeat watchdog
  if (!serial_->set_heartbeat(heartbeat_ms_)) {
    RCLCPP_WARN(rclcpp::get_logger("DDSM115Hardware"), "Failed to set heartbeat");
  }

  // Set each motor to speed loop mode
  for (auto & wheel : wheels_) {
    if (!serial_->set_mode(wheel.motor_id, 2)) {
      RCLCPP_ERROR(
        rclcpp::get_logger("DDSM115Hardware"),
        "Failed to set speed mode for motor %d", wheel.motor_id);
      return CallbackReturn::ERROR;
    }
    // Reset state
    wheel.position = 0.0;
    wheel.velocity = 0.0;
    wheel.velocity_command = 0.0;
    wheel.temperature_d = 0.0;
    wheel.torque_current_d = 0.0;
    wheel.error_code_d = 0.0;
    wheel.last_raw_pos = -1;
  }

  temp_query_counter_ = 0;

  RCLCPP_INFO(rclcpp::get_logger("DDSM115Hardware"), "All motors activated in speed loop mode");
  return CallbackReturn::SUCCESS;
}

CallbackReturn DDSM115Hardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DDSM115Hardware"), "Deactivating: stopping all motors");

  if (serial_ && serial_->is_open()) {
    std::vector<int> ids;
    for (const auto & wheel : wheels_) {
      ids.push_back(wheel.motor_id);
    }
    serial_->stop_all(ids);

    // Disable heartbeat so motors don't get stuck in watchdog state
    serial_->set_heartbeat(-1);
  }

  return CallbackReturn::SUCCESS;
}

std::vector<StateInterface> DDSM115Hardware::export_state_interfaces()
{
  std::vector<StateInterface> interfaces;
  for (auto & wheel : wheels_) {
    interfaces.emplace_back(
      wheel.name, hardware_interface::HW_IF_POSITION, &wheel.position);
    interfaces.emplace_back(
      wheel.name, hardware_interface::HW_IF_VELOCITY, &wheel.velocity);
    interfaces.emplace_back(
      wheel.name, "temperature", &wheel.temperature_d);
    interfaces.emplace_back(
      wheel.name, "torque_current", &wheel.torque_current_d);
    interfaces.emplace_back(
      wheel.name, "error_code", &wheel.error_code_d);
  }
  return interfaces;
}

std::vector<CommandInterface> DDSM115Hardware::export_command_interfaces()
{
  std::vector<CommandInterface> interfaces;
  for (auto & wheel : wheels_) {
    interfaces.emplace_back(
      wheel.name, hardware_interface::HW_IF_VELOCITY, &wheel.velocity_command);
  }
  return interfaces;
}

return_type DDSM115Hardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // State is updated in write() from motor feedback.
  // Periodically query temperature for one motor (round-robin).
  temp_query_counter_++;
  if (temp_query_counter_ >= kTempQueryInterval && serial_ && serial_->is_open()) {
    temp_query_counter_ = 0;
    int wheel_idx = temp_query_wheel_;
    temp_query_wheel_ = (temp_query_wheel_ + 1) % static_cast<int>(wheels_.size());

    auto & wheel = wheels_[wheel_idx];
    auto fb = serial_->get_info(wheel.motor_id);
    if (fb.has_value() && fb->has_temperature) {
      wheel.temperature_d = static_cast<double>(fb->temperature);
      if (wheel.temperature_d > overtemp_threshold_) {
        RCLCPP_WARN(
          rclcpp::get_logger("DDSM115Hardware"),
          "Motor %d (%s) over-temperature: %.0f°C (threshold: %.0f°C)",
          wheel.motor_id, wheel.name.c_str(), wheel.temperature_d, overtemp_threshold_);
      }
    }
  }

  return return_type::OK;
}

return_type DDSM115Hardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!serial_ || !serial_->is_open()) {
    RCLCPP_ERROR_THROTTLE(
      rclcpp::get_logger("DDSM115Hardware"),
      steady_clock_, 5000,
      "Serial port not open, cannot write");
    return return_type::ERROR;
  }

  for (auto & wheel : wheels_) {
    // Convert rad/s to RPM with direction
    double rpm_float = wheel.velocity_command * kRadPerSecToRpm * wheel.direction;
    int rpm = static_cast<int>(std::round(rpm_float));

    // Clamp
    if (rpm > kMaxRpm) rpm = kMaxRpm;
    if (rpm < -kMaxRpm) rpm = -kMaxRpm;

    auto fb = serial_->set_speed(wheel.motor_id, rpm, acceleration_);
    if (!fb.has_value()) {
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("DDSM115Hardware"),
        steady_clock_, 2000,
        "No feedback from motor %d (%s)", wheel.motor_id, wheel.name.c_str());
      continue;
    }

    // Update velocity from feedback (RPM → rad/s, with direction)
    wheel.velocity = static_cast<double>(fb->speed) * kRpmToRadPerSec * wheel.direction;

    // Update position from encoder wrap detection
    if (fb->has_position) {
      update_position(wheel, fb->position);
    }

    // Update torque current
    wheel.torque_current_d = static_cast<double>(fb->torque);

    // Track errors
    if (fb->error != 0 && static_cast<int>(wheel.error_code_d) != fb->error) {
      RCLCPP_WARN(
        rclcpp::get_logger("DDSM115Hardware"),
        "Motor %d (%s) error code: 0x%02X",
        wheel.motor_id, wheel.name.c_str(), fb->error);
    }
    wheel.error_code_d = static_cast<double>(fb->error);
  }

  return return_type::OK;
}

void DDSM115Hardware::update_position(WheelState & wheel, int raw_pos)
{
  if (wheel.last_raw_pos < 0) {
    // First reading — initialize without accumulating
    wheel.last_raw_pos = raw_pos;
    return;
  }

  int delta = raw_pos - wheel.last_raw_pos;

  // Detect wrap-around
  if (delta < -kRawPosHalf) {
    delta += kRawPosRange;  // forward wrap (32767 → 0)
  } else if (delta > kRawPosHalf) {
    delta -= kRawPosRange;  // reverse wrap (0 → 32767)
  }

  // Convert to radians and apply direction
  wheel.position += (static_cast<double>(delta) / kRawPosRange) * 2.0 * M_PI * wheel.direction;
  wheel.last_raw_pos = raw_pos;
}

}  // namespace ddsm115_ros2_driver

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  ddsm115_ros2_driver::DDSM115Hardware, hardware_interface::SystemInterface)
