#include "my_robot_hardware/robotiq_modbus_client.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <thread>

namespace my_robot_hardware
{

namespace
{
constexpr uint16_t kActionRegister = 0x03E8;  // output registers (commands)
constexpr uint16_t kStatusRegister = 0x07D0;  // input registers (status)
constexpr uint8_t kWriteMultipleRegisters = 0x10;
constexpr uint8_t kReadInputRegisters = 0x04;
constexpr std::chrono::milliseconds kResponseTimeout{100};

speed_t to_speed(int baud_rate)
{
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default: return B115200;
  }
}
}  // namespace

RobotiqModbusClient::~RobotiqModbusClient() { close(); }

bool RobotiqModbusClient::open(const std::string & device, int baud_rate, uint8_t slave_id)
{
  close();
  slave_id_ = slave_id;

  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    return false;
  }

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    close();
    return false;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, to_speed(baud_rate));
  cfsetospeed(&tty, to_speed(baud_rate));
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE);  // 8N1
  tty.c_cflag |= CS8;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    // A pseudo terminal (the UR tool tunnel) may refuse some settings; that is harmless.
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void RobotiqModbusClient::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool RobotiqModbusClient::activate(std::chrono::duration<double> timeout)
{
  // rACT = 0: reset, required before a fresh activation.
  if (!write_action_registers({0x00, 0x00, 0x00, 0x00, 0x00, 0x00})) {
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // rACT = 1: activate. The gripper opens and closes once to calibrate.
  if (!write_action_registers({0x01, 0x00, 0x00, 0x00, 0x00, 0x00})) {
    return false;
  }

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto status = read_status();
    if (status && status->activated && status->activation_status == 3) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return false;
}

bool RobotiqModbusClient::move(uint8_t position, uint8_t speed, uint8_t force)
{
  // byte0: rACT=1 | rGTO=1 (0x09); byte1-2 reserved; byte3 position; byte4 speed; byte5 force.
  return write_action_registers({0x09, 0x00, 0x00, position, speed, force});
}

std::optional<RobotiqStatus> RobotiqModbusClient::read_status()
{
  std::vector<uint8_t> request{
    slave_id_, kReadInputRegisters,
    static_cast<uint8_t>(kStatusRegister >> 8), static_cast<uint8_t>(kStatusRegister & 0xFF),
    0x00, 0x03};
  append_crc(request);

  std::vector<uint8_t> response;
  if (!transact(request, response, 11)) {  // id, fc, byte count, 6 data bytes, 2 crc
    return std::nullopt;
  }
  if (response[2] != 6) {
    return std::nullopt;
  }

  const uint8_t * d = &response[3];
  RobotiqStatus s;
  s.activated = (d[0] & 0x01) != 0;
  s.go_to = (d[0] & 0x08) != 0;
  s.activation_status = (d[0] >> 4) & 0x03;
  s.object_status = (d[0] >> 6) & 0x03;
  s.fault = d[2];
  s.position_request = d[3];
  s.position = d[4];
  s.current = d[5];
  return s;
}

bool RobotiqModbusClient::write_action_registers(const std::vector<uint8_t> & six_bytes)
{
  std::vector<uint8_t> request{
    slave_id_, kWriteMultipleRegisters,
    static_cast<uint8_t>(kActionRegister >> 8), static_cast<uint8_t>(kActionRegister & 0xFF),
    0x00, 0x03,  // 3 registers
    0x06};       // 6 bytes
  request.insert(request.end(), six_bytes.begin(), six_bytes.end());
  append_crc(request);

  std::vector<uint8_t> response;
  return transact(request, response, 8);  // id, fc, addr(2), count(2), crc(2)
}

bool RobotiqModbusClient::transact(
  const std::vector<uint8_t> & request, std::vector<uint8_t> & response, size_t expected_size)
{
  if (fd_ < 0) {
    return false;
  }
  tcflush(fd_, TCIFLUSH);  // drop stale bytes from an earlier timed-out reply

  size_t written = 0;
  while (written < request.size()) {
    const ssize_t n = ::write(fd_, request.data() + written, request.size() - written);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        continue;
      }
      return false;
    }
    written += static_cast<size_t>(n);
  }

  // Read the first 2 bytes to detect a Modbus exception reply (function code | 0x80, 5 bytes).
  response.assign(expected_size, 0);
  if (!read_exact(response.data(), 2, kResponseTimeout)) {
    return false;
  }
  if (response[0] != slave_id_ || (response[1] & 0x80) != 0 || response[1] != request[1]) {
    return false;
  }
  if (!read_exact(response.data() + 2, expected_size - 2, kResponseTimeout)) {
    return false;
  }

  const uint16_t crc = crc16(response.data(), expected_size - 2);
  return response[expected_size - 2] == (crc & 0xFF) && response[expected_size - 1] == (crc >> 8);
}

bool RobotiqModbusClient::read_exact(
  uint8_t * buffer, size_t size, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  size_t received = 0;
  while (received < size) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (remaining.count() <= 0) {
      return false;
    }
    pollfd pfd{fd_, POLLIN, 0};
    const int ready = ::poll(&pfd, 1, static_cast<int>(remaining.count()));
    if (ready <= 0) {
      if (ready < 0 && errno == EINTR) {
        continue;
      }
      return false;
    }
    const ssize_t n = ::read(fd_, buffer + received, size - received);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        continue;
      }
      return false;
    }
    received += static_cast<size_t>(n);
  }
  return true;
}

uint16_t RobotiqModbusClient::crc16(const uint8_t * data, size_t size)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x0001) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001)
                           : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

void RobotiqModbusClient::append_crc(std::vector<uint8_t> & frame)
{
  const uint16_t crc = crc16(frame.data(), frame.size());
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));  // Modbus RTU: low byte first
  frame.push_back(static_cast<uint8_t>(crc >> 8));
}

}  // namespace my_robot_hardware
