# Recovered ROS 2 workspace

This workspace contains source from the UTEC team's original robotics project archive. It is the high-level controller and visualization portion of the PCB screwing manipulator. The original archive included several prototype iterations, logs and generated ROS build trees.

## Source map

| Component | File |
| --- | --- |
| URDF kinematics, Pinocchio Jacobians, DLS IK and quintic trajectories | [robot_kinematics.py](src/my_first_pkg/my_first_pkg/robot_kinematics.py) |
| Earlier analytical DH implementation | [Functions_pruebas.py](src/my_first_pkg/my_first_pkg/Functions_pruebas.py) |
| Cartesian closed-loop control at 50 Hz | [control_cinematico.py](src/my_first_pkg/my_first_pkg/control_cinematico.py) |
| Interactive point-to-point IK and FK telemetry | [Ik_node.py](src/my_first_pkg/my_first_pkg/Ik_node.py), [Fk_node.py](src/my_first_pkg/my_first_pkg/Fk_node.py) |
| Servo substitute for RViz without hardware | [sim_servo_node.py](src/my_first_pkg/my_first_pkg/sim_servo_node.py) |
| OpenCV hole detection and metric coordinates | [camara_node.py](src/my_first_pkg/my_first_pkg/camara_node.py) |
| 4-revolute-joint model, STL geometry, launch files | [my_robot_description](src/my_robot_description/) |

The maintained subset uses the URDF-referenced Pinocchio implementation. The DH implementation is included as earlier modelling evidence. Package names and control code originate from the project. Workspace recovery fixed portable model resolution, ROS package metadata and entry points, simulator joint names and camera backend selection. Two numerical corrections were also made: the DH pose helper now returns the rotation quaternion, and pose IK success requires both position and pointing tolerances.

## Build on Ubuntu 22.04 / ROS 2 Humble

With ROS 2 Humble, rosdep and colcon installed, open a terminal in this directory and run:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

The Python environment needs NumPy, Pinocchio, OpenCV and the ROS cv_bridge and message packages. Check that `python3 -c "import pinocchio"` works in the ROS environment.

### Visualize without the physical robot

```bash
ros2 launch my_robot_description sim_launch.py
```

In RViz, choose `base_link` as Fixed Frame and add a RobotModel display. In a separate terminal with the workspace sourced:

```bash
ros2 run my_first_pkg FK_node
```

Use **one** of the interactive command producers, either `ros2 run my_first_pkg Ik_node` or `ros2 run my_first_pkg control_cinematico`. Enter X Y Z in centimetres. Run the simulator without a connected ESP32 controller for this demonstration.

### Vision node

```bash
ros2 run my_first_pkg camara_node --ros-args -p camera_index:=0 -p show_gui:=false
```

The camera publishes `geometry_msgs/PoseArray` on `/detected_holes` in metres relative to the PCB ROI, plus an optional annotated image. The recovered nodes expose the related control and vision interfaces; the original camera-to-base transform, complete automatic fastening orchestration and firmware were not in the archive.

### Interfaces

| Topic | Message | Convention |
| --- | --- | --- |
| /joint_commands | std_msgs/Float32MultiArray | Four target angles, degrees |
| /joint_states | sensor_msgs/JointState | Four positions, radians |
| /ee_position | geometry_msgs/PointStamped | End effector, metres in base_link |
| /detected_holes | geometry_msgs/PoseArray | PCB ROI-relative metric points |
| /hole_detection/image_annotated | sensor_msgs/Image | Annotated camera image |

## Offline checks

With Python, NumPy and Pinocchio available, run:

```bash
python -m unittest discover -s tests -v
```

These tests validate the recovered model and mesh references, numerical Jacobian, reachable-position IK, pose-alignment rejection, quaternion conversion and quintic endpoint conditions. Simulation and physical hardware commissioning require a ROS 2 Humble environment and project-specific hardware calibration. The original micro-ROS agent is an upstream dependency; its generated build files are excluded. The ESP32 firmware is still to be recovered.

Team and project context are documented in the [main README](../README.md).
