"""Offline regression checks: no ROS initialization, serial access or publishing."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[3]
RELAY = ROOT / "c50c_ws/scripts/c50c_cmd_vel_relay.py"
BRIDGE = ROOT / "c50c_ws/src/c50c_chassis_bridge/c50c_chassis_bridge/bridge_node.py"


def message(vx=0.0, wz=0.0, vy=0.0):
    return SimpleNamespace(
        linear=SimpleNamespace(x=vx, y=vy, z=0.0),
        angular=SimpleNamespace(x=0.0, y=0.0, z=wz))


def load_pure_logic():
    # Extract production functions instead of importing ROS or opening hardware.
    tree = ast.parse(RELAY.read_text())
    nodes = [n for n in tree.body
             if (isinstance(n, ast.Assign) and any(
                 isinstance(t, ast.Name) and t.id in {"VX_LIMIT", "WZ_LIMIT"}
                 for t in n.targets))
             or (isinstance(n, ast.FunctionDef) and n.name in {"clamp", "sanitize"})]
    ns = {"math": math, "Twist": object}
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(RELAY), "exec"), ns)
    tree = ast.parse(BRIDGE.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "C50CBridge")
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "on_cmd_vel")
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(BRIDGE), "exec"), ns)
    return ns


LOGIC = load_pure_logic()


class BridgeState:
    use_twist_stamped = False
    ready = True
    motion_enabled = True
    manual_active = False
    aux_active = False
    manual_max_vx = 0.5
    max_vx = 0.15
    max_wz = 0.5
    manual_max_wz = 0.8
    def __init__(self):
        self.target_vx = self.target_wz = 0.1
        self.last_cmd_at = None
    def clear_cmd(self):
        self.target_vx = self.target_wz = 0.0
        self.last_cmd_at = None
    def warn_slow(self, *args):
        pass


# on_cmd_vel records monotonic receipt time, but never constructs a ROS node.
LOGIC["time"] = __import__("time")


class MotionLimits(unittest.TestCase):
    def test_relay_caps_both_directions(self):
        self.assertEqual(LOGIC["sanitize"](message(0.6, 0.9)), (0.15, 0.5))
        self.assertEqual(LOGIC["sanitize"](message(-0.6, -0.9)), (-0.15, -0.5))
        self.assertEqual(LOGIC["sanitize"](message(0.1, 0.2)), (0.1, 0.2))

    def test_nonfinite_in_any_axis_clears_entire_command(self):
        for field in ("linear", "angular"):
            for axis in ("x", "y", "z"):
                for value in (math.nan, math.inf, -math.inf):
                    msg = message(0.1, 0.2)
                    setattr(getattr(msg, field), axis, value)
                    self.assertEqual(LOGIC["sanitize"](msg), (0.0, 0.0))
                    state = BridgeState()
                    LOGIC["on_cmd_vel"](state, msg)
                    self.assertEqual((state.target_vx, state.target_wz), (0.0, 0.0))

    def test_relay_drops_finite_lateral_axis(self):
        self.assertEqual(LOGIC["sanitize"](message(0.1, 0.2, 0.3)), (0.1, 0.2))

    def test_direct_bridge_input_cannot_bypass_software_caps(self):
        for sign in (1, -1):
            state = BridgeState()
            LOGIC["on_cmd_vel"](state, message(sign * 0.6, sign * 0.9))
            self.assertEqual((state.target_vx, state.target_wz),
                             (sign * 0.15, sign * 0.5))

    def test_manual_cap_is_separate_from_navigation_cap(self):
        state = BridgeState()
        state.manual_active = True
        LOGIC["on_cmd_vel"](state, message(0.6,0.9))
        self.assertEqual(state.target_vx,0.5)
        self.assertEqual(state.target_wz,0.8)
        state.manual_active = False
        LOGIC["on_cmd_vel"](state, message(0.6,0.9))
        self.assertEqual(state.target_vx,0.15)
        self.assertEqual(state.target_wz,0.5)

    def test_bridge_still_rejects_out_of_firmware_range(self):
        state = BridgeState()
        LOGIC["on_cmd_vel"](state, message(0.8, 0.0))
        self.assertEqual((state.target_vx, state.target_wz), (0.0, 0.0))

    def test_profile_limits_and_geometry(self):
        p = ROOT / "fastlio2_nav2/src/unitree_topo_nav/config/topo_nav_diff_car.yaml"
        c = yaml.safe_load(p.read_text())["/**"]["ros__parameters"]
        self.assertFalse(c["allow_strafe"])
        self.assertEqual(c["max_vy"], 0)
        self.assertEqual(c["min_vy"], 0)
        self.assertEqual((c["robot_body_length"], c["robot_body_width"]), (0.55, 0.55))
        self.assertEqual(c["max_vx"], LOGIC["VX_LIMIT"])
        self.assertEqual(c["max_wz"], LOGIC["WZ_LIMIT"])
        for lower, upper in [("min_vx", "max_vx"), ("min_wz", "max_wz"),
                             ("start_boost_vx", "max_vx"), ("start_boost_wz", "max_wz")]:
            self.assertLessEqual(c[lower], c[upper])
        tree = ast.parse(BRIDGE.read_text())
        defaults = {}
        for n in ast.walk(tree):
            if (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                    and n.func.attr == "declare_parameter" and len(n.args) >= 2
                    and isinstance(n.args[0], ast.Constant)
                    and isinstance(n.args[1], ast.Constant)):
                defaults[n.args[0].value] = n.args[1].value
        self.assertEqual(defaults["max_vx"], c["max_vx"])
        self.assertEqual(defaults["max_wz"], c["max_wz"])


if __name__ == "__main__":
    unittest.main()
