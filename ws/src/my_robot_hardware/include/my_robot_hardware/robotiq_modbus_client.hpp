#ifndef MY_ROBOT_HARDWARE__ROBOTIQ_MODBUS_CLIENT_HPP_
#define MY_ROBOT_HARDWARE__ROBOTIQ_MODBUS_CLIENT_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace my_robot_hardware
{

/// Decoded content of the Robotiq 2F input registers (0x07D0..0x07D2).
struct RobotiqStatus
{
  bool activated = false;         // gACT
  bool go_to = false;             // gGTO
  uint8_t activation_status = 0;  // gSTA: 0 reset, 1 in progress, 3 complete
  uint8_t object_status = 0;      // gOBJ: 0 moving, 1/2 object detected, 3 at requested pos
  uint8_t fault = 0;              // gFLT
  uint8_t position_request = 0;   // echo of the last position request
  uint8_t position = 0;           // gPO: 0 = fully open, 255 = fully closed
  uint8_t current = 0;            // gCU
};

/// Minimal Modbus RTU client for a Robotiq 2F-85/140 gripper on a serial device.
/// On a UR e-Series the device is the virtual tty that ur_robot_driver's tool
/// communication creates (default /tmp/ttyUR), which tunnels to the tool flange RS-485.
class RobotiqModbusClient
{
public:
  RobotiqModbusClient() = default;
  ~RobotiqModbusClient();

  RobotiqModbusClient(const RobotiqModbusClient &) = delete;
  RobotiqModbusClient & operator=(const RobotiqModbusClient &) = delete;

  bool open(const std::string & device, int baud_rate, uint8_t slave_id);
  void close();
  bool is_open() const { return fd_ >= 0; }

  /// Clear rACT (reset), then set rACT and wait until gSTA reports activation complete.
  bool activate(std::chrono::duration<double> timeout);

  /// Request a position (0 open .. 255 closed) with the given speed and force (0..255).
  bool move(uint8_t position, uint8_t speed, uint8_t force);

  std::optional<RobotiqStatus> read_status();

private:
  bool write_action_registers(const std::vector<uint8_t> & six_bytes);
  bool transact(const std::vector<uint8_t> & request, std::vector<uint8_t> & response,
                size_t expected_size);
  bool read_exact(uint8_t * buffer, size_t size, std::chrono::milliseconds timeout);

  static uint16_t crc16(const uint8_t * data, size_t size);
  static void append_crc(std::vector<uint8_t> & frame);

  int fd_ = -1;
  uint8_t slave_id_ = 0x09;
};

}  // namespace my_robot_hardware

#endif  // MY_ROBOT_HARDWARE__ROBOTIQ_MODBUS_CLIENT_HPP_
