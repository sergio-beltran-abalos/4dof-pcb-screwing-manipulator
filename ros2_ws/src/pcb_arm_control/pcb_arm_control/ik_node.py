#!/usr/bin/env python3
"""
ik_node.py
----------
Nodo de Cinematica Inversa (IK) interactivo.
Ingresas X Y Z (cm) por teclado, el nodo calcula los angulos articulares
con Pinocchio y los publica en /joint_commands para mover el brazo real.
"""

import threading
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import JointState

from pcb_arm_control.robot_kinematics import RobotKinematics, default_urdf_path

URDF = default_urdf_path()
EE_FRAME = "end_effector"
ROBOT_TO_MODEL = np.array([1.0, 1.0, 1.0, 1.0])
ERR_MAX_CM = 1.5    # umbral de rechazo si la IK no converge bien cerca del punto (1.5 cm)


class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')
        self.kin = RobotKinematics(URDF, ee_frame_name=EE_FRAME)

        self.pub = self.create_publisher(Float32MultiArray, '/joint_commands', 10)
        self.create_subscription(JointState, '/joint_states', self.cb, 10)

        self.q_current = np.zeros(4)
        self.lock = threading.Lock()   # proteje q_current entre el hilo del input y el callback

        threading.Thread(target=self.loop, daemon=True).start()
        print("\n=== IK NODE (marco directo, +X adelante) ===")
        print("Ingresa X Y Z en cm\n")

    def cb(self, msg: JointState):
        q = np.array(msg.position, dtype=float)
        if len(q) >= 4:
            with self.lock:
                self.q_current = q[:4] * ROBOT_TO_MODEL

    def loop(self):
        while rclpy.ok():
            try:
                txt = input("X Y Z (cm): ")
                c = [float(v) for v in txt.split()]
                if len(c) != 3:
                    print("Necesito 3 valores"); continue

                xdes = np.array(c) / 100.0
                with self.lock:
                    q0 = self.q_current.copy()

                q, ok, err_mm = self.kin.ik_position(xdes, q0)
                fk_cm = self.kin.fk(q) * 100
                err_cm = err_mm / 10.0

                print(f"  Pedido (cm): {np.round(c, 2)}")
                print(f"  FK     (cm): {np.round(fk_cm, 2)}")
                print(f"  Error  (cm): {err_cm:.2f}")
                print(f"  Q     (deg): {np.round(np.degrees(q), 1)}")

                if not ok or err_cm > ERR_MAX_CM:
                    print("  >> No alcanzable, NO enviado\n")
                    continue

                m = Float32MultiArray()
                m.data = (np.degrees(q) * ROBOT_TO_MODEL).tolist()
                self.pub.publish(m)
                print("  >> Enviado\n")

            except ValueError:
                print("Entrada invalida")


def main(args=None):
    rclpy.init(args=args)
    node = IKNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
