#!/usr/bin/env python3
"""
sim_launch.py
--------------
Levanta todo lo necesario para probar el brazo en RViz sin hardware real:
  - robot_state_publisher (lee el URDF, publica TF segun /joint_states)
  - sim_servo_node (simula los servos: /joint_commands -> /joint_states)
  - rviz2

Uso:
  ros2 launch pcb_arm_description sim_launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from pathlib import Path



def generate_launch_description():
    share = Path(FindPackageShare("pcb_arm_description").find("pcb_arm_description"))
    robot_description = (share / "urdf" / "pcb_screwing_arm.urdf").read_text(encoding="utf-8")

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='pcb_arm_control',
            executable='sim_servo_node',
            name='sim_servo_node',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
        ),
    ])
