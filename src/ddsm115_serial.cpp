// Copyright (c) 2025 Adnan Amir / RENA Labs
// Licensed under the MIT License. See LICENSE file in the project root.

#include "ddsm115_ros2_driver/ddsm115_serial.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>

#include <nlohmann/json.hpp>

namespace ddsm115_ros2_driver
{

DDSM115Serial::DDSM115Serial(const std::string & port, int baudrate)
: port_(port), baudrate_(baudrate)
{
}

DDSM115Serial::~DDSM115Serial()
{
  close();
}

bool DDSM115Serial::open()
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (fd_ >= 0) {
    return true;  // already open
  }

  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    std::cerr << "Failed to open " << port_ << ": " << strerror(errno) << std::endl;
    return false;
  }

  // Clear non-blocking flag after open (we use poll() for timeouts)
  int flags = fcntl(fd_, F_GETFL, 0);
  fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);

  // Configure termios
  struct termios tty;
  memset(&tty, 0, sizeof(tty));

  if (tcgetattr(fd_, &tty) != 0) {
    std::cerr << "tcgetattr failed: " << strerror(errno) << std::endl;
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  // Baud rate
  speed_t baud;
  switch (baudrate_) {
    case 9600: baud = B9600; break;
    case 19200: baud = B19200; break;
    case 38400: baud = B38400; break;
    case 57600: baud = B57600; break;
    case 115200: baud = B115200; break;
    case 230400: baud = B230400; break;
    case 460800: baud = B460800; break;
    default:
      std::cerr << "Unsupported baud rate: " << baudrate_ << std::endl;
      ::close(fd_);
      fd_ = -1;
      return false;
  }
  cfsetispeed(&tty, baud);
  cfsetospeed(&tty, baud);

  // 8N1, no flow control
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cflag |= CLOCAL | CREAD;

  // Raw mode (no canonical processing, no echo, no signals)
  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
  tty.c_oflag &= ~OPOST;

  // Non-blocking reads (we use poll() instead)
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    std::cerr << "tcsetattr failed: " << strerror(errno) << std::endl;
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  // Flush any stale data
  tcflush(fd_, TCIOFLUSH);

  return true;
}

void DDSM115Serial::close()
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool DDSM115Serial::is_open() const
{
  return fd_ >= 0;
}

bool DDSM115Serial::send_json(const std::string & json_str)
{
  if (fd_ < 0) {
    return false;
  }

  std::string msg = json_str + "\n";
  ssize_t written = ::write(fd_, msg.c_str(), msg.size());
  if (written < 0) {
    std::cerr << "Serial write failed: " << strerror(errno) << std::endl;
    return false;
  }
  // Ensure all bytes are transmitted before reading response
  tcdrain(fd_);
  return static_cast<size_t>(written) == msg.size();
}

std::optional<std::string> DDSM115Serial::read_response(int timeout_ms)
{
  if (fd_ < 0) {
    return std::nullopt;
  }

  std::string buffer;
  buffer.reserve(512);

  struct pollfd pfd;
  pfd.fd = fd_;
  pfd.events = POLLIN;

  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  while (true) {
    auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (remaining.count() <= 0) {
      return std::nullopt;  // timeout
    }

    int ret = poll(&pfd, 1, static_cast<int>(remaining.count()));
    if (ret < 0) {
      if (errno == EINTR) {
        continue;
      }
      std::cerr << "poll() failed: " << strerror(errno) << std::endl;
      return std::nullopt;
    }
    if (ret == 0) {
      return std::nullopt;  // timeout
    }

    char buf[256];
    ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }
      std::cerr << "Serial read failed: " << strerror(errno) << std::endl;
      return std::nullopt;
    }
    if (n == 0) {
      continue;
    }

    buffer.append(buf, static_cast<size_t>(n));

    // The ESP32 firmware sends a JSON line followed by a raw hex debug line.
    // Extract all complete lines and return the first one starting with '{'.
    std::string::size_type search_from = 0;
    while (true) {
      auto nl_pos = buffer.find('\n', search_from);
      if (nl_pos == std::string::npos) {
        break;
      }

      std::string line = buffer.substr(search_from, nl_pos - search_from);
      // Strip trailing \r
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }

      search_from = nl_pos + 1;

      // Return the first JSON line
      if (!line.empty() && line.front() == '{') {
        // Consume everything we've processed from the buffer
        // (discard remaining debug lines)
        if (search_from < buffer.size()) {
          // Drain any remaining complete lines from the buffer
          // by reading a bit more to clear the debug line
          auto extra_remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
          if (extra_remaining.count() > 0) {
            int extra_timeout = std::min(static_cast<int>(extra_remaining.count()), 20);
            int r = poll(&pfd, 1, extra_timeout);
            if (r > 0) {
              char drain[256];
              ::read(fd_, drain, sizeof(drain));  // discard trailing debug line
            }
          }
        }
        return line;
      }
    }

    // Guard against garbage flooding
    if (buffer.size() > 1024) {
      std::cerr << "Response too large, discarding" << std::endl;
      return std::nullopt;
    }
  }
}

std::optional<MotorFeedback> DDSM115Serial::parse_feedback(const std::string & json_str)
{
  try {
    auto j = nlohmann::json::parse(json_str);

    // Check for CRC error response: {"T":20010,"crc":0}
    if (j.contains("crc")) {
      std::cerr << "Motor CRC error in response" << std::endl;
      return std::nullopt;
    }

    int t_val = j.value("T", 0);
    if (t_val != 20010 && t_val != 20011) {
      // Not a motor feedback response
      return std::nullopt;
    }

    MotorFeedback fb;
    fb.id = j.value("id", 0);
    fb.mode = j.value("mode", 0);
    fb.torque = j.value("tor", 0);
    fb.speed = j.value("spd", 0);
    fb.error = j.value("err", 0);

    if (j.contains("pos")) {
      fb.position = j["pos"].get<int>();
      fb.has_position = true;
    }
    if (j.contains("temp")) {
      fb.temperature = j["temp"].get<int>();
      fb.has_temperature = true;
    }

    return fb;
  } catch (const nlohmann::json::exception & e) {
    std::cerr << "JSON parse error: " << e.what() << " input: " << json_str << std::endl;
    return std::nullopt;
  }
}

// --- Public API ---

bool DDSM115Serial::set_motor_type(int type)
{
  std::lock_guard<std::mutex> lock(mutex_);

  nlohmann::json cmd;
  cmd["T"] = 11002;
  cmd["type"] = type;

  if (!send_json(cmd.dump())) {
    return false;
  }

  // This command may or may not return a response — read with short timeout
  read_response(100);
  return true;
}

bool DDSM115Serial::set_heartbeat(int timeout_ms)
{
  std::lock_guard<std::mutex> lock(mutex_);

  nlohmann::json cmd;
  cmd["T"] = 11001;
  cmd["time"] = timeout_ms;

  if (!send_json(cmd.dump())) {
    return false;
  }

  read_response(100);
  return true;
}

bool DDSM115Serial::set_mode(int id, int mode)
{
  std::lock_guard<std::mutex> lock(mutex_);

  nlohmann::json cmd;
  cmd["T"] = 10012;
  cmd["id"] = id;
  cmd["mode"] = mode;

  if (!send_json(cmd.dump())) {
    return false;
  }

  // Mode change returns a raw hex debug line (no JSON) — just drain it
  read_response(300);
  return true;
}

std::optional<MotorFeedback> DDSM115Serial::set_speed(int id, int rpm, int acceleration)
{
  std::lock_guard<std::mutex> lock(mutex_);

  // Clamp RPM to valid range
  if (rpm > 200) rpm = 200;
  if (rpm < -200) rpm = -200;

  nlohmann::json cmd;
  cmd["T"] = 10010;
  cmd["id"] = id;
  cmd["cmd"] = rpm;
  cmd["act"] = acceleration;

  if (!send_json(cmd.dump())) {
    return std::nullopt;
  }

  auto resp = read_response(200);
  if (!resp.has_value()) {
    return std::nullopt;
  }

  return parse_feedback(resp.value());
}

bool DDSM115Serial::stop_motor(int id)
{
  std::lock_guard<std::mutex> lock(mutex_);

  nlohmann::json cmd;
  cmd["T"] = 10000;
  cmd["id"] = id;

  if (!send_json(cmd.dump())) {
    return false;
  }

  read_response(100);
  return true;
}

bool DDSM115Serial::stop_all(const std::vector<int> & ids)
{
  bool all_ok = true;
  for (int id : ids) {
    if (!stop_motor(id)) {
      all_ok = false;
    }
  }
  return all_ok;
}

std::optional<MotorFeedback> DDSM115Serial::get_info(int id)
{
  std::lock_guard<std::mutex> lock(mutex_);

  nlohmann::json cmd;
  cmd["T"] = 10032;
  cmd["id"] = id;

  if (!send_json(cmd.dump())) {
    return std::nullopt;
  }

  auto resp = read_response(200);
  if (!resp.has_value()) {
    return std::nullopt;
  }

  return parse_feedback(resp.value());
}

}  // namespace ddsm115_ros2_driver
