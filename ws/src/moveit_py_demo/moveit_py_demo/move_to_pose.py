"""Plan and execute a pose goal for the Panda arm with MoveItPy.

Requires the Panda controllers running, e.g.:
    ros2 launch moveit_resources_panda_moveit_config demo.launch.py
then:
    ros2 launch moveit_py_demo move_to_pose.launch.py
"""
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit.planning import MoveItPy
from rclpy.logging import get_logger


def main():
    rclpy.init()
    logger = get_logger('moveit_py_demo')

    robot = MoveItPy(node_name='moveit_py_demo')
    arm = robot.get_planning_component('panda_arm')

    arm.set_start_state_to_current_state()
    goal = PoseStamped()
    goal.header.frame_id = 'panda_link0'
    goal.pose.orientation.x = 1.0
    goal.pose.orientation.w = 0.0
    goal.pose.position.x = 0.28
    goal.pose.position.y = 0.2
    goal.pose.position.z = 0.5
    arm.set_goal_state(pose_stamped_msg=goal, pose_link='panda_link8')

    result = arm.plan()
    rc = 1
    if result:
        logger.info('Plan found, executing')
        robot.execute(result.trajectory, controllers=[])
        rc = 0
    else:
        logger.error('Planning failed')

    robot.shutdown()
    rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
