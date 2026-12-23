#!/usr/bin/env python3
"""
fk_node.py
----------
Nodo de Cinematica Directa (FK) en tiempo real.
Escucha /joint_states, calcula la posicion X,Y,Z del efector final con
Pinocchio y la muestra en vivo por terminal ademas de publicarla en un
topico para poder verla en RViz/Foxglove.
"""

import sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped

from pcb_arm_control.robot_kinematics import RobotKinematics, default_urdf_path

URDF = default_urdf_path()
EE_FRAME = "end_effector"     # nombre EXACTO del frame en el URDF
BASE_FRAME = "base_link"       # AJUSTA al frame raiz de tu URDF (para RViz)
ROBOT_TO_MODEL = np.array([1.0, 1.0, 1.0, 1.0])  # signos motor -> modelo


class FKNode(Node):
    def __init__(self):
        super().__init__('fk_node')
        self.kin = RobotKinematics(URDF, ee_frame_name=EE_FRAME)

        self.create_subscription(JointState, '/joint_states', self.cb, 10)
        self.pub = self.create_publisher(PointStamped, '/ee_position', 10)

        self.get_logger().info("FK node listo. Esperando /joint_states...")

    def cb(self, msg: JointState):
        q = np.array(msg.position, dtype=float)
        if len(q) < 4:
            return
        q = q[:4] * ROBOT_TO_MODEL

        pos = self.kin.fk(q)      # metros (unidad nativa de Pinocchio/URDF)
        pos_cm = pos * 100.0

        # Publica para poder verlo en RViz / Foxglove / otros nodos (en metros, estandar ROS)
        pmsg = PointStamped()
        pmsg.header.stamp = self.get_clock().now().to_msg()
        pmsg.header.frame_id = BASE_FRAME
        pmsg.point.x, pmsg.point.y, pmsg.point.z = pos.tolist()
        self.pub.publish(pmsg)

        # Lectura en vivo en la misma linea de la terminal
        sys.stdout.write(
            f"\r EE  X={pos_cm[0]:7.2f}cm  Y={pos_cm[1]:7.2f}cm  Z={pos_cm[2]:7.2f}cm   "
        )
        sys.stdout.flush()


def main(args=None):
    rclpy.init(args=args)
    node = FKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
