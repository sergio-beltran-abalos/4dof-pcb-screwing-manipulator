"""Offline checks for the recovered URDF and kinematics implementation."""
import sys
import unittest
from unittest.mock import patch
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORKSPACE / "src" / "pcb_arm_control"))

from pcb_arm_control.dh_kinematics import TF2xyzquat
from pcb_arm_control.robot_kinematics import (
    RobotKinematics,
    default_urdf_path,
    trayectoria_quintica,
)


class KinematicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = RobotKinematics(default_urdf_path())
        cls.q = np.array([0.1, 0.3, 0.6, 0.0])

    def test_urdf_has_four_revolute_joints_and_all_meshes(self):
        path = Path(default_urdf_path())
        robot = ET.parse(path).getroot()
        joints = [j.get("name") for j in robot.findall("joint")
                  if j.get("type") == "revolute"]
        self.assertEqual(joints, ["joint_1", "joint_2", "joint_3", "joint_4"])
        self.assertEqual(self.kin.nq, 4)
        for mesh in robot.iter("mesh"):
            relative = mesh.attrib["filename"].removeprefix("package://pcb_arm_description/")
            self.assertTrue((path.parent.parent / relative).is_file(), relative)

    def test_position_jacobian_matches_finite_difference(self):
        delta = 1e-6
        numerical = np.column_stack([
            (self.kin.fk(self.q + delta * axis) -
             self.kin.fk(self.q - delta * axis)) / (2 * delta)
            for axis in np.eye(4)
        ])
        np.testing.assert_allclose(self.kin.jacobian_pos(self.q), numerical,
                                   atol=1e-6)

    def test_inverse_kinematics_recovers_a_reachable_position(self):
        target = self.kin.fk(self.q)
        solution, converged, error_mm = self.kin.ik_position(
            target, q0=self.q + 0.03
        )
        self.assertTrue(converged)
        self.assertLess(error_mm, 0.1)
        self.assertTrue(np.all(solution >= self.kin.q_min))
        self.assertTrue(np.all(solution <= self.kin.q_max))
        np.testing.assert_allclose(self.kin.fk(solution), target, atol=1e-4)

    def test_pose_ik_does_not_report_opposite_orientation_as_success(self):
        target = self.kin.fk(self.q)
        direction = self.kin.eje_efector(self.q)
        with patch.object(self.kin, "_build_seeds", return_value=[self.q]):
            _, aligned, _, _ = self.kin.ik_pose(
                target, eje_deseado=direction, q0=self.q, max_iter=1
            )
            _, opposite, _, _ = self.kin.ik_pose(
                target, eje_deseado=-direction, q0=self.q, max_iter=1
            )
        self.assertTrue(aligned)
        self.assertFalse(opposite)

    def test_dh_pose_helper_returns_rotation_quaternion(self):
        transform = np.array([[0.0, -1.0, 0.0, 0.1],
                              [1.0, 0.0, 0.0, 0.2],
                              [0.0, 0.0, 1.0, 0.3],
                              [0.0, 0.0, 0.0, 1.0]])
        pose = TF2xyzquat(transform)
        np.testing.assert_allclose(pose[:3], [0.1, 0.2, 0.3])
        expected = np.array([0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)])
        self.assertAlmostEqual(abs(np.dot(pose[3:], expected)), 1.0)

    def test_quintic_trajectory_has_zero_endpoint_velocity(self):
        start, finish = np.zeros(3), np.array([0.1, 0.2, -0.1])
        for time, expected in [(0.0, start), (2.0, finish)]:
            position, velocity = trayectoria_quintica(start, finish, 2.0, time)
            np.testing.assert_allclose(position, expected)
            np.testing.assert_allclose(velocity, np.zeros(3))


if __name__ == "__main__":
    unittest.main()
