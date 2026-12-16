#!/usr/bin/env python3
import importlib.util
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from launch.actions import DeclareLaunchArgument


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
TOPO_NAV_ROOT = PACKAGE_ROOT.parent / "unitree_topo_nav"
ROBOT_PROFILES = ("g1", "go2", "a2")


def _load_launch_module(path):
    spec = importlib.util.spec_from_file_location(path.stem.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _launch_arguments(launch_description):
    return {
        action.name: action
        for action in launch_description.entities
        if isinstance(action, DeclareLaunchArgument)
    }


def _default_text(action):
    values = action.default_value
    if values is None:
        return ""
    if not isinstance(values, (list, tuple)):
        values = [values]
    parts = []
    for value in values:
        parts.append(getattr(value, "text", str(value)))
    return "".join(parts)


class BringupContractTest(unittest.TestCase):
    COMMON_ARGUMENTS = {
        "robot_profile",
        "map_dir",
        "map_basename",
        "topology_file",
        "topo_nav_params_file",
        "start_localizer",
        "start_topo_nav",
        "start_safety_supervisor",
        "start_local_planner",
        "start_bridge",
        "safety_profile",
        "use_sim_time",
    }

    def test_package_manifest_lists_runtime_dependencies_without_future_local_planner(self):
        root = ET.parse(PACKAGE_ROOT / "package.xml").getroot()
        exec_depends = {element.text for element in root.findall("exec_depend")}
        expected = {
            "fastlio2",
            "localizer",
            "launch",
            "launch_ros",
            "unitree_cmd_vel_bridge",
            "unitree_nav_safety",
            "unitree_navigation_msgs",
            "unitree_topo_nav",
        }
        self.assertTrue(expected.issubset(exec_depends))
        self.assertNotIn("unitree_local_planner", exec_depends)

    def test_profiles_define_launch_files_and_runtime_defaults(self):
        for robot_profile in ROBOT_PROFILES:
            with self.subTest(robot_profile=robot_profile):
                path = PACKAGE_ROOT / "config" / "profiles" / f"{robot_profile}.yaml"
                data = yaml.safe_load(path.read_text(encoding="utf-8"))
                self.assertEqual(robot_profile, data["robot_profile"])
                self.assertEqual(
                    f"topo_nav_{robot_profile}.launch.py",
                    data["topo_nav"]["launch_file"],
                )
                self.assertEqual(
                    f"topo_nav_{robot_profile}.yaml",
                    data["topo_nav"]["params_file"],
                )
                self.assertTrue(data["default_start"]["bridge"])
                self.assertFalse(data["default_start"]["local_planner"])
                self.assertTrue(data["default_start"]["safety_supervisor"])

    def test_unified_launch_defaults_to_supervised_bridge(self):
        module = _load_launch_module(PACKAGE_ROOT / "launch" / "navigation.launch.py")
        arguments = _launch_arguments(module.generate_launch_description())
        self.assertTrue(self.COMMON_ARGUMENTS.issubset(arguments.keys()))
        self.assertEqual("diff_car", _default_text(arguments["robot_profile"]))
        self.assertEqual("false", _default_text(arguments["start_bridge"]))
        self.assertEqual("false", _default_text(arguments["start_local_planner"]))
        self.assertEqual("true", _default_text(arguments["start_safety_supervisor"]))

    def test_profile_launch_wrappers_pin_robot_profile(self):
        for robot_profile in ROBOT_PROFILES:
            with self.subTest(robot_profile=robot_profile):
                module = _load_launch_module(
                    PACKAGE_ROOT / "launch" / f"navigation_{robot_profile}.launch.py"
                )
                arguments = _launch_arguments(module.generate_launch_description())
                self.assertTrue(self.COMMON_ARGUMENTS.issubset(arguments.keys()))
                self.assertEqual(robot_profile, _default_text(arguments["robot_profile"]))
                self.assertEqual("true", _default_text(arguments["start_bridge"]))
                self.assertEqual("false", _default_text(arguments["start_local_planner"]))
                self.assertEqual("true", _default_text(arguments["start_safety_supervisor"]))

    def test_profile_topo_launch_declares_profile_bridge_argument(self):
        for robot_profile in ROBOT_PROFILES:
            with self.subTest(robot_profile=robot_profile):
                profile_path = PACKAGE_ROOT / "config" / "profiles" / f"{robot_profile}.yaml"
                profile = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
                topo_launch = TOPO_NAV_ROOT / "launch" / profile["topo_nav"]["launch_file"]
                module = _load_launch_module(topo_launch)
                arguments = _launch_arguments(module.generate_launch_description())
                self.assertIn(f"start_{robot_profile}_bridge", arguments)

    def test_profile_validation_rejects_future_components_and_uncalibrated_production(self):
        from unitree_navigation_bringup import profile_validation

        profile = profile_validation.load_profile_file(
            PACKAGE_ROOT / "config" / "profiles" / "g1.yaml"
        )
        profile_validation.validate_safety_profile(profile, "test")
        with self.assertRaisesRegex(RuntimeError, "thresholds_calibrated"):
            profile_validation.validate_safety_profile(profile, "production")
        profile_validation.validate_requested_components(
            start_safety_supervisor=True,
            start_local_planner=False,
        )
        with self.assertRaisesRegex(RuntimeError, "start_safety_supervisor"):
            profile_validation.validate_requested_components(
                start_safety_supervisor=False,
                start_local_planner=False,
                start_bridge=True,
            )
        with self.assertRaisesRegex(RuntimeError, "unitree_local_planner"):
            profile_validation.validate_requested_components(
                start_safety_supervisor=False,
                start_local_planner=True,
            )

    def test_unified_launch_contains_nav_safety_supervisor_node(self):
        source = (PACKAGE_ROOT / "launch" / "navigation.launch.py").read_text(encoding="utf-8")

        self.assertIn('package="unitree_nav_safety"', source)
        self.assertIn('executable="nav_safety_supervisor"', source)
        self.assertIn('cmd_vel_nav_topic', source)
        self.assertIn('cmd_vel_topic', source)

    def test_map_arguments_fail_fast_for_enabled_runtime_nodes(self):
        from unitree_navigation_bringup import profile_validation

        profile_validation.validate_map_arguments(
            map_dir="/maps/lab",
            topology_file="",
            start_localizer=True,
            start_topo_nav=True,
        )
        profile_validation.validate_map_arguments(
            map_dir="",
            topology_file="/maps/lab/topology.json",
            start_localizer=False,
            start_topo_nav=True,
        )
        with self.assertRaisesRegex(RuntimeError, "map_dir"):
            profile_validation.validate_map_arguments(
                map_dir="",
                topology_file="",
                start_localizer=True,
                start_topo_nav=False,
            )
        with self.assertRaisesRegex(RuntimeError, "topology_file"):
            profile_validation.validate_map_arguments(
                map_dir="",
                topology_file="",
                start_localizer=False,
                start_topo_nav=True,
            )


    def test_diff_car_profile_is_independent_differential_and_uses_no_unitree_bridge(self):
        from unitree_navigation_bringup import profile_validation
        with patch.object(profile_validation, "get_package_share_directory", return_value=str(PACKAGE_ROOT)):
            data = profile_validation.load_profile_file(PACKAGE_ROOT / "config/profiles/diff_car.yaml")
        self.assertEqual(data["robot_profile"], "diff_car")
        self.assertEqual(data["display_name"], "Diff_Car")
        self.assertEqual(data["motion_backend"], "c50c")
        self.assertFalse(data["default_start"]["bridge"])
        self.assertTrue(data["default_start"]["safety_supervisor"])
        self.assertEqual(data["topo_nav"]["params_file"], "topo_nav_diff_car.yaml")
        runtime = yaml.safe_load((PACKAGE_ROOT.parent / "localizer/config/runtime_profiles/diff_car.yaml").read_text())
        self.assertEqual(runtime["lio_config_file"], "fastlio_diff_car.yaml")
        self.assertEqual(runtime["localizer_config_file"], "localizer_diff_car.yaml")
        for pkg, relative in [
            ("fastlio2", "config/fastlio_diff_car.yaml"), ("fastlio2", "launch/fastlio_diff_car.launch.py"),
            ("pgo", "config/pgo_diff_car.yaml"), ("pgo", "launch/pgo_diff_car.launch.py"),
            ("localizer", "config/localizer_diff_car.yaml"),
            ("unitree_topo_nav", "config/topo_nav_diff_car.yaml"),
            ("unitree_topo_nav", "launch/topo_nav_diff_car.launch.py")]:
            self.assertTrue((PACKAGE_ROOT.parent / pkg / relative).is_file(), relative)
        topo = yaml.safe_load((TOPO_NAV_ROOT / "config/topo_nav_diff_car.yaml").read_text())["/**"]["ros__parameters"]
        self.assertEqual(topo["robot_model"], "diff_car")
        self.assertFalse(topo["allow_strafe"])
        self.assertEqual((topo["max_vx"], topo["max_wz"]), (0.15, 0.5))
        self.assertEqual((topo["robot_body_length"], topo["robot_body_width"]), (0.55, 0.55))
        wrapper = _load_launch_module(PACKAGE_ROOT / "launch/navigation_diff_car.launch.py")
        args = _launch_arguments(wrapper.generate_launch_description())
        self.assertEqual(_default_text(args["robot_profile"]), "diff_car")
        self.assertEqual(_default_text(args["start_bridge"]), "false")

    def test_diff_car_mapping_defaults_to_position_loops(self):
        pgo = PACKAGE_ROOT.parent / "pgo"
        launch = _load_launch_module(pgo / "launch/pgo_diff_car.launch.py")
        args = _launch_arguments(launch.generate_launch_description())
        filename = _default_text(args["pgo_config_file"])
        self.assertEqual(filename, "pgo_diff_car.yaml")
        config = yaml.safe_load((pgo / "config" / filename).read_text())
        self.assertEqual(config["loop_detection_mode"], 1)
        self.assertGreater(config["loop_search_radius"], 0)
        self.assertLessEqual(config["loop_search_radius"], 2.0)

    def test_diff_car_rejects_unitree_bridge_or_missing_supervisor(self):
        from unitree_navigation_bringup import profile_validation
        profile_validation.validate_requested_components(True, False, False, robot_profile="diff_car")
        with self.assertRaisesRegex(RuntimeError, "DIFF_CAR_BRIDGE_MISMATCH"):
            profile_validation.validate_requested_components(True, False, True, robot_profile="diff_car")
        with self.assertRaisesRegex(RuntimeError, "DIFF_CAR_SUPERVISOR_REQUIRED"):
            profile_validation.validate_requested_components(False, False, False, robot_profile="diff_car")


if __name__ == "__main__":
    unittest.main()
