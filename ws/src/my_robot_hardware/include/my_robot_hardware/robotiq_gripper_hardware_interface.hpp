#ifndef MY_ROBOT_HARDWARE__ROBOTIQ_GRIPPER_HARDWARE_INTERFACE_HPP_
#define MY_ROBOT_HARDWARE__ROBOTIQ_GRIPPER_HARDWARE_INTERFACE_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <thread>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "my_robot_hardware/robotiq_modbus_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace my_robot_hardware
{

/// ros2_control SystemInterface for a Robotiq 2F gripper.
///
/// Exposes one joint (the gripper's driving knuckle joint) with a `position` command interface
/// and `position` (+ optional `velocity`) state interfaces. Joint position 0 means fully open,
/// `closed_position` means fully closed; it maps linearly onto the Robotiq 0..255 range.
///
/// Serial traffic runs in a background thread, so read()/write() never block the
/// controller_manager's real-time loop (which runs at 500 Hz for a UR e-Series).
class RobotiqGripperHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RobotiqGripperHardwareInterface)

  ~RobotiqGripperHardwareInterface() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void communication_loop();
  void stop_communication_thread();
  uint8_t to_register(double joint_position) const;
  double to_joint(uint8_t register_value) const;

  // Parameters (from the <hardware> block in the ros2_control xacro)
  std::string device_name_ = "/tmp/ttyUR";
  int baud_rate_ = 115200;
  uint8_t slave_id_ = 0x09;
  double closed_position_ = 0.7929;
  uint8_t speed_ = 255;
  uint8_t force_ = 128;
  double poll_rate_ = 50.0;
  double connect_timeout_ = 15.0;
  double activation_timeout_ = 10.0;

  // Interface names, e.g. "robotiq_85_left_knuckle_joint/position"
  std::string position_state_name_;
  std::string velocity_state_name_;  // empty if the URDF declares no velocity state
  std::string position_command_name_;

  RobotiqModbusClient client_;
  std::thread comm_thread_;
  std::atomic<bool> running_{false};
  std::atomic<bool> comm_ok_{true};
  std::atomic<int> commanded_register_{-1};  // -1: nothing commanded yet
  std::atomic<double> measured_position_{0.0};
  std::atomic<uint8_t> fault_{0};

  double last_position_ = 0.0;
};

}  // namespace my_robot_hardware

#endif  // MY_ROBOT_HARDWARE__ROBOTIQ_GRIPPER_HARDWARE_INTERFACE_HPP_
