#include "my_robot_hardware/robotiq_gripper_hardware_interface.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <type_traits>
#include <unordered_map>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace my_robot_hardware
{

namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("RobotiqGripperHardwareInterface");

template <typename T>
T param_or(const std::unordered_map<std::string, std::string> & params,
           const std::string & key, T fallback)
{
  const auto it = params.find(key);
  if (it == params.end() || it->second.empty()) {
    return fallback;
  }
  if constexpr (std::is_same_v<T, std::string>) {
    return it->second;
  } else {
    return static_cast<T>(std::stod(it->second));
  }
}
}  // namespace

RobotiqGripperHardwareInterface::~RobotiqGripperHardwareInterface()
{
  stop_communication_thread();
  client_.close();
}

hardware_interface::CallbackReturn RobotiqGripperHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto & hw = info_.hardware_parameters;
  try {
    device_name_ = param_or<std::string>(hw, "device_name", device_name_);
    baud_rate_ = param_or<int>(hw, "baud_rate", baud_rate_);
    slave_id_ = static_cast<uint8_t>(param_or<int>(hw, "slave_id", slave_id_));
    closed_position_ = param_or<double>(hw, "closed_position", closed_position_);
    speed_ = static_cast<uint8_t>(std::clamp(param_or<int>(hw, "speed", speed_), 0, 255));
    force_ = static_cast<uint8_t>(std::clamp(param_or<int>(hw, "force", force_), 0, 255));
    poll_rate_ = param_or<double>(hw, "poll_rate", poll_rate_);
    connect_timeout_ = param_or<double>(hw, "connect_timeout", connect_timeout_);
    activation_timeout_ = param_or<double>(hw, "activation_timeout", activation_timeout_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(kLogger, "Invalid hardware parameter: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (closed_position_ <= 0.0 || poll_rate_ <= 0.0) {
    RCLCPP_ERROR(kLogger, "closed_position and poll_rate must be positive.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 1) {
    RCLCPP_ERROR(kLogger, "Expected exactly 1 joint, got %zu.", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto & joint = info_.joints.front();

  if (joint.command_interfaces.size() != 1 ||
    joint.command_interfaces.front().name != hardware_interface::HW_IF_POSITION)
  {
    RCLCPP_ERROR(kLogger, "Joint '%s' needs exactly one 'position' command interface.",
      joint.name.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  bool has_position_state = false;
  for (const auto & state : joint.state_interfaces) {
    if (state.name == hardware_interface::HW_IF_POSITION) {
      has_position_state = true;
    } else if (state.name == hardware_interface::HW_IF_VELOCITY) {
      velocity_state_name_ = joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
    } else {
      RCLCPP_ERROR(kLogger, "Unsupported state interface '%s' on joint '%s'.",
        state.name.c_str(), joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  if (!has_position_state) {
    RCLCPP_ERROR(kLogger, "Joint '%s' needs a 'position' state interface.", joint.name.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  position_state_name_ = joint.name + "/" + hardware_interface::HW_IF_POSITION;
  position_command_name_ = joint.name + "/" + hardware_interface::HW_IF_POSITION;

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotiqGripperHardwareInterface::on_configure(
  const rclcpp_lifecycle::State &)
{
  // ur_robot_driver creates the tool-communication tty while it starts, possibly after us.
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(connect_timeout_);
  while (!client_.open(device_name_, baud_rate_, slave_id_)) {
    if (std::chrono::steady_clock::now() > deadline) {
      RCLCPP_ERROR(kLogger, "Could not open '%s' within %.1f s. Is use_tool_communication enabled "
        "and the rs485 URCap installed on the robot?", device_name_.c_str(), connect_timeout_);
      return hardware_interface::CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
  }

  const auto status = client_.read_status();
  if (!status) {
    RCLCPP_ERROR(kLogger, "Opened '%s' but the gripper (slave id %u) does not answer.",
      device_name_.c_str(), slave_id_);
    client_.close();
    return hardware_interface::CallbackReturn::ERROR;
  }

  measured_position_ = to_joint(status->position);
  last_position_ = measured_position_;
  set_state(position_state_name_, last_position_);
  if (!velocity_state_name_.empty()) {
    set_state(velocity_state_name_, 0.0);
  }

  RCLCPP_INFO(kLogger, "Connected to Robotiq gripper on '%s'.", device_name_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotiqGripperHardwareInterface::on_activate(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(kLogger, "Activating gripper (it will open and close once to calibrate)...");
  if (!client_.activate(std::chrono::duration<double>(activation_timeout_))) {
    RCLCPP_ERROR(kLogger, "Gripper activation timed out after %.1f s.", activation_timeout_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto status = client_.read_status();
  if (status) {
    measured_position_ = to_joint(status->position);
  }
  last_position_ = measured_position_;
  set_state(position_state_name_, last_position_);
  // Hold the current opening until a controller commands something else.
  set_command(position_command_name_, last_position_);
  commanded_register_ = -1;

  comm_ok_ = true;
  running_ = true;
  comm_thread_ = std::thread(&RobotiqGripperHardwareInterface::communication_loop, this);

  RCLCPP_INFO(kLogger, "Gripper active.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotiqGripperHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  stop_communication_thread();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotiqGripperHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  stop_communication_thread();
  client_.close();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type RobotiqGripperHardwareInterface::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!comm_ok_) {
    RCLCPP_ERROR(kLogger, "Lost communication with the gripper.");
    return hardware_interface::return_type::ERROR;
  }

  const double position = measured_position_;
  set_state(position_state_name_, position);
  if (!velocity_state_name_.empty()) {
    const double dt = period.seconds();
    set_state(velocity_state_name_, dt > 0.0 ? (position - last_position_) / dt : 0.0);
  }
  last_position_ = position;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotiqGripperHardwareInterface::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const double command = get_command(position_command_name_);
  if (std::isfinite(command)) {
    commanded_register_ = to_register(command);
  }
  return hardware_interface::return_type::OK;
}

void RobotiqGripperHardwareInterface::communication_loop()
{
  using clock = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<clock::duration>(
    std::chrono::duration<double>(1.0 / poll_rate_));
  // Give up after about one second of consecutive failed transactions.
  const int max_failures = std::max(3, static_cast<int>(poll_rate_));

  int last_sent = -1;
  int failures = 0;
  auto next = clock::now();

  while (running_) {
    next += period;

    const int target = commanded_register_;
    if (target >= 0 && target != last_sent) {
      if (client_.move(static_cast<uint8_t>(target), speed_, force_)) {
        last_sent = target;
      } else {
        ++failures;
      }
    }

    if (const auto status = client_.read_status()) {
      measured_position_ = to_joint(status->position);
      if (status->fault != fault_) {
        fault_ = status->fault;
        if (status->fault != 0) {
          RCLCPP_WARN(kLogger, "Gripper reports fault code 0x%02X.", status->fault);
        }
      }
      failures = 0;
    } else {
      ++failures;
    }

    if (failures >= max_failures) {
      comm_ok_ = false;
    }

    std::this_thread::sleep_until(next);
    if (clock::now() > next + period) {
      next = clock::now();  // we fell behind (slow link); do not try to catch up
    }
  }
}

void RobotiqGripperHardwareInterface::stop_communication_thread()
{
  running_ = false;
  if (comm_thread_.joinable()) {
    comm_thread_.join();
  }
}

uint8_t RobotiqGripperHardwareInterface::to_register(double joint_position) const
{
  const double ratio = std::clamp(joint_position / closed_position_, 0.0, 1.0);
  return static_cast<uint8_t>(std::lround(ratio * 255.0));
}

double RobotiqGripperHardwareInterface::to_joint(uint8_t register_value) const
{
  return closed_position_ * static_cast<double>(register_value) / 255.0;
}

}  // namespace my_robot_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  my_robot_hardware::RobotiqGripperHardwareInterface, hardware_interface::SystemInterface)
