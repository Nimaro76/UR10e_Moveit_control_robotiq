// Plan and execute a pose goal for the Panda arm with MoveGroupInterface.
// Requires a running move_group, e.g.:
//   ros2 launch moveit_resources_panda_moveit_config demo.launch.py
#include <memory>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "move_to_pose",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  auto logger = node->get_logger();

  // MoveGroupInterface needs its node spinning for joint states / action feedback
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  using moveit::planning_interface::MoveGroupInterface;
  MoveGroupInterface move_group(node, node->get_parameter_or<std::string>("group", "panda_arm"));
  move_group.setMaxVelocityScalingFactor(0.5);
  move_group.setMaxAccelerationScalingFactor(0.5);

  geometry_msgs::msg::Pose target;
  target.orientation.x = 1.0;  // gripper pointing down
  target.orientation.w = 0.0;
  target.position.x = 0.28;
  target.position.y = -0.2;
  target.position.z = 0.5;
  move_group.setPoseTarget(target);

  MoveGroupInterface::Plan plan;
  const bool ok = static_cast<bool>(move_group.plan(plan));
  int rc = 1;
  if (ok)
  {
    RCLCPP_INFO(logger, "Plan found with %zu waypoints, executing",
                plan.trajectory.joint_trajectory.points.size());
    rc = move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS ? 0 : 1;
    RCLCPP_INFO(logger, rc == 0 ? "Execution succeeded" : "Execution failed");
  }
  else
  {
    RCLCPP_ERROR(logger, "Planning failed");
  }

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return rc;
}
