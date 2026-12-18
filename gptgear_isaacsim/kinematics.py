"""numpy-only forward / inverse kinematics for omnitec-bot, parsed from its URDF.

Frames: everything here is in the robot ``base_link`` frame unless stated.
Quaternions are wxyz.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ARMS = ("left", "right")
ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
FINGER_JOINTS = ("left_finger", "right_finger")

# Tool centre point (between the finger pads) in the <arm>_Spicilist_Gripper frame.
# The gripper approach axis is -Y of that frame.
TCP_OFFSET = np.array([0.0, -0.155, 0.0])


# --------------------------------------------------------------------------- math
def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rot_axis(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def mat_to_quat(m):
    """Rotation matrix -> unit quaternion wxyz (w >= 0)."""
    t = np.trace(m)
    if t > 0:
        s = 2 * np.sqrt(t + 1)
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0] * 4
        q[0] = (m[k, j] - m[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (m[j, i] + m[i, j]) / s
        q[1 + k] = (m[k, i] + m[i, k]) / s
    q = np.asarray(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def quat_to_mat(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_log(m):
    """Rotation matrix -> rotation vector."""
    c = np.clip((np.trace(m) - 1) / 2, -1.0, 1.0)
    a = np.arccos(c)
    if a < 1e-9:
        return np.zeros(3)
    v = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
    if np.pi - a < 1e-6:  # near pi: use the diagonal
        axis = np.sqrt(np.maximum((np.diag(m) + 1) / 2, 0))
        axis *= np.sign(v + 1e-12)
        return axis / np.linalg.norm(axis) * a
    return v / (2 * np.sin(a)) * a


# ----------------------------------------------------------------------- the model
@dataclass
class Joint:
    name: str
    parent: str
    child: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float
    fixed: bool


class OmnitecKinematics:
    def __init__(self, urdf_path: str | Path):
        root = ET.parse(str(urdf_path)).getroot()
        self.joints: dict[str, Joint] = {}
        self.parent_of: dict[str, str] = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            a = j.find("axis")
            lim = j.find("limit")
            joint = Joint(
                name=j.get("name"),
                parent=j.find("parent").get("link"),
                child=j.find("child").get("link"),
                xyz=np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]),
                rpy=np.array([float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]),
                axis=np.array([float(v) for v in (a.get("xyz") if a is not None else "1 0 0").split()]),
                lower=float(lim.get("lower")) if lim is not None else 0.0,
                upper=float(lim.get("upper")) if lim is not None else 0.0,
                fixed=j.get("type") == "fixed",
            )
            self.joints[joint.name] = joint
            self.parent_of[joint.child] = joint.name

    # chain of joint names from base_link to ``link``
    def chain(self, link: str) -> list[str]:
        names = []
        while link in self.parent_of:
            name = self.parent_of[link]
            names.append(name)
            link = self.joints[name].parent
        return names[::-1]

    def link_transform(self, link: str, q: dict[str, float]) -> np.ndarray:
        """4x4 base_link <- link transform."""
        t = np.eye(4)
        for name in self.chain(link):
            j = self.joints[name]
            step = np.eye(4)
            step[:3, :3] = rot_rpy(*j.rpy)
            step[:3, 3] = j.xyz
            if not j.fixed:
                motion = np.eye(4)
                motion[:3, :3] = rot_axis(j.axis, q.get(name, 0.0))
                step = step @ motion
            t = t @ step
        return t

    # ---------------------------------------------------------------- arm helpers
    @staticmethod
    def arm_joint_names(arm: str) -> list[str]:
        return [f"{arm}_arm_{n}" for n in ARM_JOINTS]

    def limits(self, arm: str) -> tuple[np.ndarray, np.ndarray]:
        names = self.arm_joint_names(arm)
        return (np.array([self.joints[n].lower for n in names]), np.array([self.joints[n].upper for n in names]))

    def tcp_transform(self, arm: str, q_arm) -> np.ndarray:
        q = dict(zip(self.arm_joint_names(arm), q_arm))
        t = self.link_transform(f"{arm}_arm_Spicilist_Gripper", q)
        tcp = np.eye(4)
        tcp[:3, 3] = TCP_OFFSET
        return t @ tcp

    def camera_link_transform(self, arm: str, q_arm) -> np.ndarray:
        q = dict(zip(self.arm_joint_names(arm), q_arm))
        return self.link_transform(f"{arm}_arm_camera_link", q)

    def jacobian(self, arm: str, q_arm, eps: float = 1e-6) -> np.ndarray:
        """6x5 numeric Jacobian of the TCP (position; rotation vector in base frame)."""
        base = self.tcp_transform(arm, q_arm)
        jac = np.zeros((6, len(q_arm)))
        for i in range(len(q_arm)):
            dq = np.array(q_arm, float)
            dq[i] += eps
            t = self.tcp_transform(arm, dq)
            jac[:3, i] = (t[:3, 3] - base[:3, 3]) / eps
            jac[3:, i] = rot_log(t[:3, :3] @ base[:3, :3].T) / eps
        return jac

    def ik(self, arm: str, target: np.ndarray, q_init, *, rot_weight: float = 0.3,
           reg_weight: float = 1e-3, max_nfev: int = 200):
        """Bounded least-squares IK for the 5-DoF arm toward a 4x4 TCP target.

        Position is weighted 1 (per metre), orientation ``rot_weight`` (per radian): a
        5-DoF arm cannot match every orientation, so position wins. A small pull toward
        ``q_init`` keeps successive solutions continuous. Returns (q, pos_err_m, rot_err_rad).
        """
        from scipy.optimize import least_squares

        lo, hi = self.limits(arm)
        q0 = np.clip(np.array(q_init, float), lo + 1e-6, hi - 1e-6)

        def residual(q):
            t = self.tcp_transform(arm, q)
            return np.r_[target[:3, 3] - t[:3, 3],
                         rot_weight * rot_log(target[:3, :3] @ t[:3, :3].T),
                         reg_weight * (q - q0)]

        sol = least_squares(residual, q0, bounds=(lo, hi), method="trf", max_nfev=max_nfev,
                            xtol=1e-10, ftol=1e-10, gtol=1e-10)
        q = sol.x
        t = self.tcp_transform(arm, q)
        return q, float(np.linalg.norm(target[:3, 3] - t[:3, 3])), float(
            np.linalg.norm(rot_log(target[:3, :3] @ t[:3, :3].T)))
