#!/usr/bin/env python3
"""
control_xyz_node.py
--------------------
Control cinematico (CLIK) para llevar el efector a un X,Y,Z deseado.
Cada bloque del codigo corresponde a un bloque del diagrama:

  [Trayectoria quintica] -> [Error + ganancia Kp] -> [Jacobiano Pinocchio]
        -> [Integrador] -> [Robot real] -> (feedback) [FK real] -> vuelve al error
"""

import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import JointState

from pcb_arm_control.robot_kinematics import RobotKinematics, trayectoria_quintica, default_urdf_path

URDF = default_urdf_path()
EE_FRAME = "end_effector"
ROBOT_TO_MODEL = np.array([1.0, 1.0, 1.0, 1.0])

RATE_HZ = 50.0        # frecuencia del lazo de control
T_TRAY = 2.5           # duracion del tramo quintico (s)
KP = 4.0                # ganancia de realimentacion
STOP_ERR_MM = 2.0      # error para dar por terminado el movimiento


class ControlXYZNode(Node):
    def __init__(self):
        super().__init__('control_xyz_node')
        self.kin = RobotKinematics(URDF, ee_frame_name=EE_FRAME)

        self.pub = self.create_publisher(Float32MultiArray, '/joint_commands', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_state, 10)

        self.q_real = np.zeros(4)
        self.have_state = False
        self.lock = threading.Lock()

        self.moving = False
        self.p0 = self.pf = self.t0 = None

        self.create_timer(1.0 / RATE_HZ, self.control_loop)
        threading.Thread(target=self.input_loop, daemon=True).start()
        print("\n=== CONTROL CINEMATICO XYZ (CLIK + Pinocchio) ===")
        print("Ingresa X Y Z en cm\n")

    # -------------------------------------------------- [FK real] (feedback)
    def cb_state(self, msg: JointState):
        q = np.array(msg.position, dtype=float)
        if len(q) >= 4:
            with self.lock:
                self.q_real = q[:4] * ROBOT_TO_MODEL
                self.have_state = True

    # -------------------------------------------------- entrada del usuario
    def input_loop(self):
        while rclpy.ok():
            try:
                txt = input("X Y Z (cm): ")
                c = [float(v) for v in txt.split()]
                if len(c) != 3:
                    print("Necesito 3 valores"); continue
                if not self.have_state:
                    print("Aun no hay /joint_states\n"); continue

                with self.lock:
                    q_now = self.q_real.copy()

                self.p0 = self.kin.fk(q_now)
                self.pf = np.array(c) / 100.0   # cm -> m
                self.t0 = time.time()
                self.moving = True
                print(f"  Moviendo a {c} cm...\n")

            except ValueError:
                print("Entrada invalida")

    # -------------------------------------------------- lazo de control (CLIK)
    def control_loop(self):
        if not self.moving:
            return

        t = time.time() - self.t0

        # [Trayectoria quintica] -> x_des(t), v_ff(t)
        xdes, v_ff = trayectoria_quintica(self.p0, self.pf, T_TRAY, t)

        with self.lock:
            q_real = self.q_real.copy()   # <- [FK real]: estado REAL del robot

        pos_real, _, Jp, _ = self.kin._compute_all(q_real)

        # [Error + ganancia Kp]
        e = xdes - pos_real
        v_cmd = v_ff + KP * e

        # [Jacobiano (Pinocchio)] -> pseudo-inversa amortiguada (DLS)
        lam = 0.02
        qdot = Jp.T @ np.linalg.solve(Jp @ Jp.T + lam**2 * np.eye(3), v_cmd)

        # [Integrador]
        dt = 1.0 / RATE_HZ
        q_next = np.clip(q_real + qdot * dt, self.kin.q_min, self.kin.q_max)

        # [Robot real]
        m = Float32MultiArray()
        m.data = (np.degrees(q_next) * ROBOT_TO_MODEL).tolist()
        self.pub.publish(m)

        err_mm = np.linalg.norm(e) * 1000
        if t >= T_TRAY and err_mm < STOP_ERR_MM:
            print(f"  >> Llegue. Error final: {err_mm / 10:.2f} cm\n")
            self.moving = False


def main(args=None):
    rclpy.init(args=args)
    node = ControlXYZNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
