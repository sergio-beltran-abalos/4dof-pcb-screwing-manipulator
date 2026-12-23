"""
robot_kinematics.py
--------------------
Cinematica directa (FK), inversa (IK) y Jacobianos via Pinocchio, mas las
primitivas de control cinematico (resolved-rate y CLIK) para usarlas en un
loop de control ROS 2 / Micro-ROS.

Pensado para el brazo de 4 GDL (atornillado de PCB): posicion + apuntado
del efector, seguimiento de trayectorias tipo polinomio quintico.
"""

from pathlib import Path

import numpy as np
import pinocchio as pin

def default_urdf_path():
    """Resolve the bundled robot model from a source checkout or ROS installation."""
    source_model = Path(__file__).resolve().parents[2] / "pcb_arm_description" / "urdf" / "pcb_screwing_arm.urdf"
    if source_model.is_file():
        return str(source_model)
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory("pcb_arm_description")) / "urdf" / "pcb_screwing_arm.urdf")


class RobotKinematics:
    """Cinematica y control cinematico de un brazo serial cargado desde URDF."""
    def __init__(self, urdf_path, ee_frame_name="end_effector"):
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        self.ee_id = self.model.getFrameId(ee_frame_name)
        self.nq = self.model.nq
        self.q_min = self.model.lowerPositionLimit.copy()
        self.q_max = self.model.upperPositionLimit.copy()

    # ------------------------------------------------------------------
    # NUCLEO: una sola pasada de cinematica -> posicion, rotacion, jacobianos
    # (evita recalcular FK/Jacobiano por separado en cada llamada)
    # ------------------------------------------------------------------
    def _compute_all(self, q):
        q = np.asarray(q, dtype=float)
        pin.computeJointJacobians(self.model, self.data, q)   # FK + jac. articulares
        pin.updateFramePlacements(self.model, self.data)      # placements de frames
        oMf = self.data.oMf[self.ee_id]
        J6 = pin.getFrameJacobian(self.model, self.data, self.ee_id,
                                   pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        return oMf.translation.copy(), oMf.rotation.copy(), J6[:3, :].copy(), J6[3:, :].copy()

    # ------------------------------------------------------------------ FK
    def fk(self, q):
        """Posicion (3,) del efector final, en metros."""
        pos, _, _, _ = self._compute_all(q)
        return pos

    def fk_pose(self, q):
        """Posicion (3,) y matriz de rotacion (3,3) del efector final."""
        pos, rot, _, _ = self._compute_all(q)
        return pos, rot

    def eje_efector(self, q, col=2):
        """Direccion unitaria (en mundo) del eje local 'col' del efector.
        col: 0=X, 1=Y, 2=Z. Revisa en RViz cual eje 'sale' de tu herramienta."""
        _, rot, _, _ = self._compute_all(q)
        return rot[:, col].copy()

    # ------------------------------------------------------------------ Jacobianos
    def jacobian(self, q):
        """Jacobiano geometrico completo 6xn (LOCAL_WORLD_ALIGNED): [Jpos; Jori]."""
        _, _, Jp, Jo = self._compute_all(q)
        return np.vstack([Jp, Jo])

    def jacobian_pos(self, q):
        _, _, Jp, _ = self._compute_all(q)
        return Jp

    def jacobian_ori(self, q):
        _, _, _, Jo = self._compute_all(q)
        return Jo

    # ------------------------------------------------------------------ IK: solo posicion
    def ik_position(self, xdes, q0=None, lam=0.05, eps=1e-4,
                     max_iter=2000, step=0.7, seeds_extra=None):
        """
        IK numerica (DLS = Damped Least Squares), solo posicion, multi-arranque.
        Devuelve (q, ok, err_mm).
        """
        xdes = np.asarray(xdes, dtype=float)
        seeds = self._build_seeds(q0, seeds_extra)

        best_q, best_err = None, np.inf
        for s in seeds:
            q = np.clip(s.copy(), self.q_min, self.q_max)
            for _ in range(max_iter):
                pos, _, Jp, _ = self._compute_all(q)
                e = xdes - pos
                if np.linalg.norm(e) < eps:
                    return q, True, np.linalg.norm(e) * 1000
                dq = Jp.T @ np.linalg.solve(Jp @ Jp.T + lam**2 * np.eye(3), e)
                q = np.clip(q + step * dq, self.q_min, self.q_max)

            err = np.linalg.norm(xdes - self.fk(q)) * 1000
            if err < best_err:
                best_err, best_q = err, q

        ok = best_err < 10.0  # AJUSTA este umbral segun tolerancia real de atornillado
        return best_q, ok, best_err

    # ------------------------------------------------------------------ IK: posicion + orientacion
    def ik_pose(self, xdes, eje_deseado=(0.0, 0.0, -1.0), col=2, w_ori=1.0,
                q0=None, lam=0.05, eps_pos=1e-3, eps_ori=0.05,
                max_iter=3000, step=0.5, seeds_extra=None):
        """
        IK numerica (DLS), posicion + apuntado de un eje del efector hacia
        'eje_deseado' (por defecto abajo = [0,0,-1]).
        Devuelve (q, ok, err_pos_mm, apunta) donde apunta=1.0 es apuntado perfecto.
        """
        xdes = np.asarray(xdes, dtype=float)
        eje_deseado = np.asarray(eje_deseado, dtype=float)
        eje_deseado = eje_deseado / np.linalg.norm(eje_deseado)
        seeds = self._build_seeds(q0, seeds_extra, orient=True)

        best = None
        best_score = np.inf
        for s in seeds:
            q = np.clip(s.copy(), self.q_min, self.q_max)
            for _ in range(max_iter):
                pos, rot, Jp, Jo = self._compute_all(q)
                e_pos = xdes - pos
                z = rot[:, col]
                e_ori = np.cross(z, eje_deseado)

                angle_error = np.arccos(np.clip(np.dot(z, eje_deseado), -1.0, 1.0))
                if np.linalg.norm(e_pos) < eps_pos and angle_error < eps_ori:
                    break

                J_aug = np.vstack([Jp, w_ori * Jo])
                e_aug = np.concatenate([e_pos, w_ori * e_ori])
                dq = J_aug.T @ np.linalg.solve(J_aug @ J_aug.T + lam**2 * np.eye(6), e_aug)
                q = np.clip(q + step * dq, self.q_min, self.q_max)

            pos, rot, _, _ = self._compute_all(q)
            err_pos = np.linalg.norm(xdes - pos)
            apunta = float(np.dot(rot[:, col], eje_deseado))
            score = err_pos + w_ori * (1.0 - apunta) * 0.1
            if score < best_score:
                best_score = score
                best = (q.copy(), err_pos * 1000, apunta)

        q_best, err_pos_mm, apunta = best
        angle_error = np.arccos(np.clip(apunta, -1.0, 1.0))
        ok = err_pos_mm < 10.0 and angle_error < eps_ori
        return q_best, ok, err_pos_mm, apunta

    def _build_seeds(self, q0, seeds_extra, orient=False):
        seeds = []
        if q0 is not None:
            seeds.append(np.asarray(q0, dtype=float))
        default = [np.array([0, 0.5, 0.5, 0]), np.array([0, 0.3, 0.8, 0]),
                   np.array([0, 0.8, 0.3, 0])]
        if orient:
            default += [np.array([0, 0.6, 0.6, -0.5]), np.array([0, 0.4, 0.7, -0.8])]
        seeds += default
        if seeds_extra:
            seeds += [np.asarray(s, dtype=float) for s in seeds_extra]
        return seeds

    # ==================================================================
    # CONTROL CINEMATICO
    # ==================================================================
    def qdot_resolved_rate(self, q, v_lin_des, v_ang_des=None, lam=0.02):
        """
        Control cinematico de VELOCIDAD (resolved-rate motion control).
        Dada una velocidad deseada del efector, devuelve la velocidad
        articular qdot = J^+ * v_des (pseudo-inversa amortiguada).
        """
        v_lin_des = np.asarray(v_lin_des, dtype=float)
        if v_ang_des is None:
            J = self.jacobian_pos(q)
            v = v_lin_des
        else:
            v_ang_des = np.asarray(v_ang_des, dtype=float)
            J = self.jacobian(q)
            v = np.concatenate([v_lin_des, v_ang_des])
        n = J.shape[0]
        qdot = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(n), v)
        return qdot

    def clik_step(self, q, xdes, xdot_ff=None, Kp=4.0, dt=0.01, lam=0.02,
                  qdot_max=None):
        """
        Un paso de Closed-Loop Inverse Kinematics: control cinematico CON
        realimentacion para SEGUIR una trayectoria (xdes(t), xdot_ff(t)),
        por ejemplo la salida de un polinomio quintico.

            e      = xdes - fk(q)
            v_cmd  = xdot_ff + Kp * e        <- realimentacion proporcional
            qdot   = Jpos^+ * v_cmd          <- DLS pseudo-inversa
            q_next = q + qdot * dt           <- integracion (Euler)

        Llamar en cada tick del loop de control. Devuelve (q_next, qdot, err_mm).
        """
        if xdot_ff is None:
            xdot_ff = np.zeros(3)
        pos, _, Jp, _ = self._compute_all(q)
        e = np.asarray(xdes, dtype=float) - pos
        v_cmd = np.asarray(xdot_ff, dtype=float) + Kp * e
        qdot = Jp.T @ np.linalg.solve(Jp @ Jp.T + lam**2 * np.eye(3), v_cmd)
        if qdot_max is not None:
            qdot = np.clip(qdot, -qdot_max, qdot_max)
        q_next = np.clip(q + qdot * dt, self.q_min, self.q_max)
        return q_next, qdot, np.linalg.norm(e) * 1000

    # ------------------------------------------------------------------
    def manipulability(self, q):
        """Indice de Yoshikawa sqrt(det(J Jt)). Cerca de 0 = cerca de singularidad.
        Util para frenar o alertar antes de perder controlabilidad."""
        Jp = self.jacobian_pos(q)
        return float(np.sqrt(max(np.linalg.det(Jp @ Jp.T), 0.0)))


# ======================================================================
# Generador de trayectoria (polinomio quintico), para alimentar clik_step
# ======================================================================
def trayectoria_quintica(p0, pf, T, t):
    """
    Trayectoria punto a punto por eje, con velocidad y aceleracion nulas
    en los extremos (perfil suave, estandar para brazos con servos).
    Devuelve (pos, vel) evaluados en el tiempo t (0<=t<=T).
    """
    p0 = np.asarray(p0, dtype=float)
    pf = np.asarray(pf, dtype=float)
    tau = np.clip(t / T, 0.0, 1.0)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    sd = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T
    pos = p0 + (pf - p0) * s
    vel = (pf - p0) * sd
    return pos, vel


# ======================================================================
# Ejemplo de uso: FK -> IK -> control cinematico (CLIK) siguiendo un
# polinomio quintico, simulando el acercamiento a un agujero de PCB.
# ======================================================================
if __name__ == "__main__":
    URDF = default_urdf_path()
    kin = RobotKinematics(URDF, ee_frame_name="end_effector")

    q = np.array([0.0, 0.5, 0.5, 0.0])
    p0 = kin.fk(q)
    pf = p0 + np.array([0.02, 0.0, -0.01])  # ej: 2cm en X, -1cm en Z

    T, dt = 2.0, 0.01
    t = 0.0
    print("Simulando seguimiento CLIK de trayectoria quintica...")
    while t <= T:
        xdes, xdot_ff = trayectoria_quintica(p0, pf, T, t)
        q, qdot, err_mm = kin.clik_step(q, xdes, xdot_ff, Kp=4.0, dt=dt)
        t += dt

    print("q final (deg):", np.round(np.degrees(q), 2))
    print("Error final vs pf (mm):", np.linalg.norm(kin.fk(q) - pf) * 1000)
    print("Manipulabilidad final:", kin.manipulability(q))
