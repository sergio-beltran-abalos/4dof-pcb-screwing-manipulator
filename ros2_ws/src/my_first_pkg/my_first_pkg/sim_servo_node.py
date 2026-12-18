#!/usr/bin/env python3
"""
sim_servo_node.py
------------------
Simulador de servos: reemplaza al hardware real (ESP32/Placa V2.0) para
poder probar fk_node / ik_node / control_cinematico en RViz sin el robot.

- Escucha /joint_commands (angulos objetivo en grados, igual que el robot real)
- Mueve un estado interno hacia el objetivo a velocidad angular limitada
  (simula la velocidad de los MG996R)
- Publica /joint_states en tiempo real, que robot_state_publisher usa para
  mover el modelo del brazo en RViz
"""

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import JointState

# AJUSTA: deben coincidir EXACTO con los <joint name="..."> del URDF, en orden
JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4"]

RATE_HZ = 50.0
VEL_MAX_DEG_S = 180.0            # velocidad angular maxima simulada del servo
ROBOT_TO_MODEL = np.array([1.0, 1.0, 1.0, 1.0])  # mismo mapeo que usan tus nodos


class SimServoNode(Node):
    def __init__(self):
        super().__init__('sim_servo_node')
        self.q_sim = np.zeros(4)      # estado simulado (convencion MODELO, rad)
        self.q_target = np.zeros(4)   # objetivo (convencion MODELO, rad)

        self.create_subscription(Float32MultiArray, '/joint_commands', self.cb_cmd, 10)
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(1.0 / RATE_HZ, self.step)

        self.get_logger().info("Simulador de servos listo (reemplaza al ESP32 real)")

    def cb_cmd(self, msg: Float32MultiArray):
        deg_hw = np.array(msg.data[:4], dtype=float)
        if deg_hw.size != 4 or not np.all(np.isfinite(deg_hw)):
            self.get_logger().warning("Comando ignorado: se requieren cuatro angulos finitos")
            return
        self.q_target = np.radians(deg_hw) * ROBOT_TO_MODEL   # hardware -> modelo

    def step(self):
        dt = 1.0 / RATE_HZ
        vel_max = np.radians(VEL_MAX_DEG_S)
        d = self.q_target - self.q_sim
        d_clipped = np.clip(d, -vel_max * dt, vel_max * dt)
        self.q_sim = self.q_sim + d_clipped

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = (self.q_sim * ROBOT_TO_MODEL).tolist()   # modelo -> hardware
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimServoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
