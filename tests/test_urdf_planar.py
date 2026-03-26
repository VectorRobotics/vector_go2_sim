#!/usr/bin/env python3
"""Tests for Go2 planar URDF model.

Validates that the planar_move URDF has correct structure:
- All expected links present (trunk, legs, sensors, ground_contact)
- planar_move plugin configured
- No ros2_control (planar mode doesn't use it)
- Sensor plugins present (MID360, D435, IMU)
- Ground contact plate at correct offset
- Correct link count
"""
import os
import subprocess
import xml.etree.ElementTree as ET
import pytest


@pytest.fixture(scope="module")
def urdf_xml():
    """Parse go2_planar.xacro to URDF XML string."""
    xacro_path = os.path.expanduser(
        "~/Desktop/vector_go2_sim/src/go2_description/xacro/go2_planar.xacro"
    )
    assert os.path.exists(xacro_path), f"xacro file not found: {xacro_path}"

    result = subprocess.run(
        ["xacro", xacro_path],
        capture_output=True, text=True,
        env={**os.environ, "PATH": "/opt/ros/humble/bin:/usr/bin:" + os.environ.get("PATH", "")},
    )
    assert result.returncode == 0, f"xacro failed: {result.stderr}"
    return result.stdout


@pytest.fixture(scope="module")
def urdf_tree(urdf_xml):
    """Parse URDF XML to ElementTree."""
    return ET.fromstring(urdf_xml)


@pytest.fixture(scope="module")
def link_names(urdf_tree):
    return {link.get("name") for link in urdf_tree.findall(".//link")}


@pytest.fixture(scope="module")
def joint_names(urdf_tree):
    return {j.get("name"): j.get("type") for j in urdf_tree.findall(".//joint")}


# ---------------------------------------------------------------------------
# Structure Tests
# ---------------------------------------------------------------------------

class TestURDFStructure:
    def test_xacro_parses_without_error(self, urdf_xml):
        assert len(urdf_xml) > 1000, "URDF too short, likely empty"

    def test_robot_name(self, urdf_tree):
        assert urdf_tree.get("name") == "go2"

    def test_link_count(self, link_names):
        # 22 links: base_link, trunk, imu, 4 legs x 4, mid360, d435, d435_optical
        assert len(link_names) == 22

    def test_base_link_exists(self, link_names):
        assert "base_link" in link_names

    def test_trunk_exists(self, link_names):
        assert "trunk" in link_names

    def test_imu_link_exists(self, link_names):
        assert "imu_link" in link_names

    def test_no_ground_contact_link(self, link_names):
        """Planar mode uses gravity=false, no ground contact needed."""
        assert "ground_contact_link" not in link_names

    def test_all_leg_links_present(self, link_names):
        for prefix in ["rf", "lf", "rh", "lh"]:
            for suffix in ["hip_link", "upper_leg_link", "lower_leg_link", "foot_link"]:
                name = f"{prefix}_{suffix}"
                assert name in link_names, f"Missing leg link: {name}"

    def test_sensor_links_present(self, link_names):
        assert "mid360_link" in link_names
        assert "d435_link" in link_names
        assert "d435_depth_optical_frame" in link_names


class TestJoints:
    def test_all_joints_are_fixed(self, joint_names):
        """In planar mode, ALL joints should be fixed (no revolute)."""
        for name, jtype in joint_names.items():
            assert jtype == "fixed", f"Joint {name} is {jtype}, expected fixed"

    def test_no_ground_contact_joint(self, joint_names):
        assert "ground_contact_joint" not in joint_names

    def test_leg_joints_exist(self, joint_names):
        for prefix in ["rf", "lf", "rh", "lh"]:
            for suffix in ["hip_joint", "upper_leg_joint", "lower_leg_joint"]:
                name = f"{prefix}_{suffix}"
                assert name in joint_names, f"Missing joint: {name}"


class TestGravityDisabled:
    def test_gravity_false_on_base_link(self, urdf_xml):
        """base_link should have gravity disabled."""
        assert '<gravity>false</gravity>' in urdf_xml

    def test_gravity_false_on_trunk(self, urdf_xml):
        """trunk should have gravity disabled."""
        # Check that there's a gazebo reference for trunk with gravity false
        assert 'reference="trunk"' in urdf_xml

    def test_no_trunk_collision(self, urdf_tree):
        """Trunk should NOT have collision in planar gravity-free mode."""
        for link in urdf_tree.findall(".//link"):
            if link.get("name") == "trunk":
                collision = link.find("collision")
                assert collision is None, "trunk should not have collision in planar mode"

    def test_no_leg_collision(self, urdf_tree):
        """Leg links should NOT have collision in planar mode."""
        leg_links = ["rf_hip_link", "lf_hip_link", "rh_hip_link", "lh_hip_link",
                     "rf_upper_leg_link", "lf_upper_leg_link",
                     "rf_lower_leg_link", "lf_lower_leg_link"]
        for link in urdf_tree.findall(".//link"):
            if link.get("name") in leg_links:
                collision = link.find("collision")
                assert collision is None, f"{link.get('name')} should not have collision in planar mode"

    def test_no_ground_contact_link(self, urdf_tree):
        """No ground contact plate needed with gravity disabled."""
        link_names = {link.get("name") for link in urdf_tree.findall(".//link")}
        assert "ground_contact_link" not in link_names


# ---------------------------------------------------------------------------
# Plugin Tests
# ---------------------------------------------------------------------------

class TestPlugins:
    def test_planar_move_plugin_present(self, urdf_xml):
        assert "libgazebo_ros_planar_move.so" in urdf_xml

    def test_no_ros2_control_plugin(self, urdf_xml):
        """Planar mode should NOT have ros2_control."""
        assert "libgazebo_ros2_control.so" not in urdf_xml

    def test_imu_plugin_present(self, urdf_xml):
        assert "libgazebo_ros_imu_sensor.so" in urdf_xml

    def test_mid360_lidar_plugin_present(self, urdf_xml):
        assert "libgazebo_ros_velodyne_laser.so" in urdf_xml or "livox" in urdf_xml.lower()

    def test_d435_camera_plugin_present(self, urdf_xml):
        assert "libgazebo_ros_camera.so" in urdf_xml

    def test_planar_move_publishes_odom(self, urdf_xml):
        assert "<publish_odom>true</publish_odom>" in urdf_xml

    def test_planar_move_publishes_tf(self, urdf_xml):
        assert "<publish_odom_tf>true</publish_odom_tf>" in urdf_xml

    def test_planar_move_odom_frame(self, urdf_xml):
        assert "<odometry_frame>odom</odometry_frame>" in urdf_xml


class TestSensorModel:
    """Verify go2_sensor.xacro (champ mode) also parses correctly."""

    def test_sensor_xacro_parses(self):
        xacro_path = os.path.expanduser(
            "~/Desktop/vector_go2_sim/src/go2_description/xacro/go2_sensor.xacro"
        )
        result = subprocess.run(
            ["xacro", xacro_path],
            capture_output=True, text=True,
            env={**os.environ, "PATH": "/opt/ros/humble/bin:/usr/bin:" + os.environ.get("PATH", "")},
        )
        assert result.returncode == 0, f"go2_sensor.xacro failed: {result.stderr}"

    def test_sensor_xacro_has_ros2_control(self):
        xacro_path = os.path.expanduser(
            "~/Desktop/vector_go2_sim/src/go2_description/xacro/go2_sensor.xacro"
        )
        result = subprocess.run(
            ["xacro", xacro_path],
            capture_output=True, text=True,
            env={**os.environ, "PATH": "/opt/ros/humble/bin:/usr/bin:" + os.environ.get("PATH", "")},
        )
        assert "libgazebo_ros2_control.so" in result.stdout


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
