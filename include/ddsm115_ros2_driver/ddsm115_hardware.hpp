// Copyright (c) 2025 Adnan Amir / RENA Labs
// Licensed under the MIT License. See LICENSE file in the project root.

#ifndef DDSM115_ROS2_DRIVER__DDSM115_HARDWARE_HPP_
#define DDSM115_ROS2_DRIVER__DDSM115_HARDWARE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "ddsm115_ros2_driver/ddsm115_serial.hpp"
#include "ddsm115_ros2_driver/visibility_control.h"

using hardware_interface::CallbackReturn;
using hardware_interface::CommandInterface;
using hardware_interface::HardwareInfo;
using hardware_interface::return_type;
using hardware_interface::StateInterface;

namespace ddsm115_ros2_driver
{

/// Per-wheel state tracked by the hardware interface.
struct WheelState
{
  std::string name;
  int motor_id = 0;
  int direction = 1;              ///< +1 or -1 to flip motor direction
  double position = 0.0;          ///< Cumulative position in radians
  double velocity = 0.0;          ///< Current velocity in rad/s
  double velocity_command = 0.0;  ///< Commanded velocity in rad/s
  double temperature_d = 0.0;     ///< Temperature in °C (double for state interface)
  double torque_current_d = 0.0;  ///< Raw torque current (double for state interface)
  double error_code_d = 0.0;      ///< Error code (double for state interface)
  int last_raw_pos = -1;          ///< Last raw position for wrap detection (-1 = uninitialized)
};

/// ros2_control SystemInterface for 4x DDSM115 motors via ESP32 Driver HAT.
///
/// Provides velocity command interfaces and position/velocity state interfaces
/// for use with diff_drive_controller. Communicates with the ESP32 over USB
/// serial using JSON commands.
class DDSM115Hardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(DDSM115Hardware)

  DDSM115_ROS2_DRIVER_PUBLIC
  CallbackReturn on_init(const HardwareInfo & info) override;

  DDSM115_ROS2_DRIVER_PUBLIC
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  DDSM115_ROS2_DRIVER_PUBLIC
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  DDSM115_ROS2_DRIVER_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  DDSM115_ROS2_DRIVER_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  DDSM115_ROS2_DRIVER_PUBLIC
  std::vector<StateInterface> export_state_interfaces() override;

  DDSM115_ROS2_DRIVER_PUBLIC
  std::vector<CommandInterface> export_command_interfaces() override;

  DDSM115_ROS2_DRIVER_PUBLIC
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  DDSM115_ROS2_DRIVER_PUBLIC
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// Update wheel position using wrap detection on raw encoder value.
  void update_position(WheelState & wheel, int raw_pos);

  std::unique_ptr<DDSM115Serial> serial_;
  std::vector<WheelState> wheels_;

  // Hardware parameters (from URDF)
  std::string port_;
  int baudrate_ = 115200;
  int heartbeat_ms_ = 2000;
  int acceleration_ = 3;
  double overtemp_threshold_ = 80.0;

  // Persistent clock for RCLCPP_*_THROTTLE macros (avoids dangling-reference segfault)
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  // Temperature query rotation: query one motor per N read() cycles
  int temp_query_counter_ = 0;
  int temp_query_wheel_ = 0;  ///< Which wheel to query next
  static constexpr int kTempQueryInterval = 60;  // ~3s at 20Hz
};

}  // namespace ddsm115_ros2_driver

#endif  // DDSM115_ROS2_DRIVER__DDSM115_HARDWARE_HPP_
