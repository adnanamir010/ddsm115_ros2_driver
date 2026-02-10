// Copyright (c) 2025 Adnan Amir / RENA Labs
// Licensed under the MIT License. See LICENSE file in the project root.

#ifndef DDSM115_ROS2_DRIVER__DDSM115_SERIAL_HPP_
#define DDSM115_ROS2_DRIVER__DDSM115_SERIAL_HPP_

#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ddsm115_ros2_driver
{

/// Feedback data parsed from a DDSM115 JSON response.
struct MotorFeedback
{
  int id = 0;
  int mode = 0;
  int torque = 0;        ///< Raw torque current
  int speed = 0;         ///< RPM (signed)
  int position = 0;      ///< 0-32767 (0-360°), from CTRL response
  int temperature = 0;   ///< °C, from INFO response (replaces position)
  int error = 0;         ///< Fault code bitmask
  bool has_position = false;   ///< True if response contained 'pos' field
  bool has_temperature = false; ///< True if response contained 'temp' field
};

/// Low-level serial communication with the DDSM Driver HAT (A) ESP32.
///
/// The ESP32 accepts newline-terminated JSON commands over USB serial and
/// translates them to RS485 for the DDSM115 motors. Each command returns
/// a JSON feedback response.
///
/// Thread-safe: all operations are serialized by an internal mutex.
class DDSM115Serial
{
public:
  /// @param port Serial port path (e.g. "/dev/ttyACM0")
  /// @param baudrate Baud rate (default 115200)
  explicit DDSM115Serial(const std::string & port, int baudrate = 115200);
  ~DDSM115Serial();

  // Non-copyable
  DDSM115Serial(const DDSM115Serial &) = delete;
  DDSM115Serial & operator=(const DDSM115Serial &) = delete;

  /// Open the serial port and configure termios.
  /// @return true on success
  bool open();

  /// Close the serial port.
  void close();

  /// @return true if the serial port file descriptor is valid
  bool is_open() const;

  // --- Initialization commands (call once after open) ---

  /// Tell the ESP32 which motor type is connected.
  /// Must be called once per power cycle before sending control commands.
  /// @param type Motor type: 115 for DDSM115, 210 for DDSM210
  bool set_motor_type(int type = 115);

  /// Configure the ESP32 heartbeat watchdog.
  /// If no command is received within timeout_ms, all motors stop.
  /// @param timeout_ms Timeout in milliseconds. -1 to disable.
  bool set_heartbeat(int timeout_ms = 2000);

  /// Set the control mode for a specific motor.
  /// @param id Motor ID (1-4)
  /// @param mode 1=current loop, 2=speed loop, 3=position loop
  bool set_mode(int id, int mode = 2);

  // --- Control commands ---

  /// Send a speed command and return motor feedback.
  /// @param id Motor ID (1-4)
  /// @param rpm Target speed in RPM (signed, -200 to 200)
  /// @param acceleration Acceleration time in 0.1ms per RPM (higher = smoother)
  /// @return Feedback with position/speed/error, or nullopt on failure
  std::optional<MotorFeedback> set_speed(int id, int rpm, int acceleration = 3);

  /// Stop a specific motor.
  /// @param id Motor ID (1-4)
  bool stop_motor(int id);

  /// Stop all motors in the given ID list.
  bool stop_all(const std::vector<int> & ids);

  // --- Query commands ---

  /// Query motor info (temperature). The response replaces 'pos' with 'temp'.
  /// @param id Motor ID (1-4)
  std::optional<MotorFeedback> get_info(int id);

private:
  /// Send a JSON string followed by newline.
  bool send_json(const std::string & json_str);

  /// Read a newline-terminated JSON response with timeout.
  /// @param timeout_ms Maximum time to wait for a complete response
  /// @return Parsed JSON string, or nullopt on timeout/error
  std::optional<std::string> read_response(int timeout_ms = 200);

  /// Parse a JSON feedback response string into MotorFeedback.
  std::optional<MotorFeedback> parse_feedback(const std::string & json_str);

  int fd_ = -1;
  std::string port_;
  int baudrate_;
  std::mutex mutex_;
};

}  // namespace ddsm115_ros2_driver

#endif  // DDSM115_ROS2_DRIVER__DDSM115_SERIAL_HPP_
