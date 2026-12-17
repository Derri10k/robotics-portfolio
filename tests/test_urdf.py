"""Check that the generated URDF describes exactly the same robot as the DH kinematics."""

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from motion_control.serial_arm import six_dof_arm

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("generate_urdf", ROOT / "ros/six_dof/generate_urdf.py")
generate_urdf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generate_urdf)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def urdf_tool_pose(root, q):
    """Walk the URDF joint chain from world to tool, like robot_state_publisher does."""
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain, link = [], "tool"
    while link in joints:
        chain.append(joints[link])
        link = joints[link].find("parent").get("link")
    T = np.eye(4)
    angles = dict(zip([f"joint{i}" for i in range(1, 7)], q))
    for joint in reversed(chain):
        origin = joint.find("origin")
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()] if origin is not None else [0, 0, 0]
        rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()] if origin is not None else [0, 0, 0]
        step = np.eye(4)
        step[:3, :3] = rpy_matrix(*rpy)
        step[:3, 3] = xyz
        T = T @ step
        if joint.get("type") == "revolute":
            theta = angles[joint.get("name")]
            rot = np.eye(4)
            rot[:3, :3] = rpy_matrix(0, 0, theta)
            T = T @ rot
    return T


@pytest.fixture(scope="module")
def urdf_root():
    return ET.fromstring(generate_urdf.generate(six_dof_arm()))


def test_urdf_matches_dh_forward_kinematics(urdf_root):
    arm = six_dof_arm()
    rng = np.random.default_rng(7)
    for _ in range(20):
        q = rng.uniform(-np.pi, np.pi, 6)
        assert urdf_tool_pose(urdf_root, q) == pytest.approx(arm.forward_kinematics(q), abs=1e-5)


def test_every_moving_link_has_mass(urdf_root):
    for link in urdf_root.findall("link"):
        if link.get("name").startswith("link"):
            assert float(link.find("inertial/mass").get("value")) > 0


def test_ros2_control_lists_all_six_joints(urdf_root):
    names = [j.get("name") for j in urdf_root.findall("ros2_control/joint")]
    assert names == [f"joint{i}" for i in range(1, 7)]


@pytest.mark.parametrize("interface", ["position", "effort"])
def test_committed_urdf_is_up_to_date(interface):
    """If this fails, run: python ros/six_dof/generate_urdf.py"""
    committed = (ROOT / "ros/six_dof" / generate_urdf.OUTPUTS[interface]).read_text()
    assert committed == generate_urdf.generate(six_dof_arm(), interface)


def test_effort_urdf_commands_torque():
    root = ET.fromstring(generate_urdf.generate(six_dof_arm(), "effort"))
    commands = {c.get("name") for c in root.findall("ros2_control/joint/command_interface")}
    assert commands == {"effort"}
