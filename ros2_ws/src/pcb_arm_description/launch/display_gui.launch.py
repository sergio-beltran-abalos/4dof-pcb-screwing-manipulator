from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from pathlib import Path


def generate_launch_description():
    pkg_path = FindPackageShare("pcb_arm_description").find("pcb_arm_description")
    urdf_file = Path(pkg_path) / "urdf" / "pcb_screwing_arm.urdf"
    robot_description = urdf_file.read_text(encoding="utf-8")

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        ),

        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            output='screen'
        )
    ])
