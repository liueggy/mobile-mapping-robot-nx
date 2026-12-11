"""Final UART gate regression, using production methods and a fake serial port."""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace
import struct
import time
from typing import Optional
import unittest

ROOT = Path(__file__).resolve().parents[3]
SOURCE = ROOT / "c50c_ws/src/c50c_chassis_bridge/c50c_chassis_bridge/bridge_node.py"


class String:
    data = ""


class Twist:
    def __init__(self):
        self.linear=SimpleNamespace(x=0.0,y=0.0,z=0.0)
        self.angular=SimpleNamespace(x=0.0,y=0.0,z=0.0)


class FakeSerial:
    def __init__(self):
        self.frames = []
    def write(self, frame):
        self.frames.append(frame)
        return len(frame)
    def close(self):
        pass


def load_class():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef, ast.Assign))]
    ns = dict(json=json, math=math, struct=struct, time=time, Optional=Optional,
              Node=object, String=String, serial=SimpleNamespace(SerialException=OSError),
              Twist=Twist, TwistStamped=object)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), "exec"), ns)
    return ns


N = load_class()
Bridge = N["C50CBridge"]


def make_bridge():
    b = Bridge.__new__(Bridge)
    b.ser = FakeSerial()
    b.rx = bytearray()
    b.owner, b.control_state, b.telemetry_status = 3, 1, 0x21
    b.owner_at = b.telemetry_at = time.monotonic()
    b.feedback_timeout = 0.5
    b.ready = True
    b.uart_requested = True
    b.manual_active = False
    b.aux_active = False
    b.manual_last_cmd_at = None
    b.publish_telemetry = lambda now: None
    b.max_vx, b.max_wz = 0.15, 0.5
    b.manual_max_wz = 0.8
    b.manual_max_vx = 0.5
    b.cmd_timeout = 0.3
    b.reconnect_sec = 2.0
    b.motion_enabled, b.motion_generation, b.motion_instance = False, 0, "a"*32
    b.target_vx = b.target_wz = 0.0
    b.last_cmd_at = None
    b.use_twist_stamped = False
    b.warn_slow = lambda *args: None
    b.read_serial = lambda now: None
    b.publish_diagnostics = lambda now: None
    b.get_logger = lambda: SimpleNamespace(info=lambda *args: None, warn=lambda *args: None)
    b.states = []
    b.motion_state_pub = SimpleNamespace(publish=lambda m: b.states.append(json.loads(m.data)))
    return b


def command(vx=0.1, wz=0.2):
    return SimpleNamespace(linear=SimpleNamespace(x=vx,y=0.0,z=0.0),
                           angular=SimpleNamespace(x=0.0,y=0.0,z=wz))


def toggle(b, enabled):
    response = SimpleNamespace(success=None, message="")
    return b.set_motion_enabled(SimpleNamespace(data=enabled), response)


class MotionGateTest(unittest.TestCase):
    def test_disabled_drops_commands_and_step_sends_only_zero(self):
        b=make_bridge()
        b.on_cmd_vel(command())
        b.step()
        self.assertIsNone(b.last_cmd_at)
        self.assertEqual(b.ser.frames, [N["FRAME_ZERO"]])

    def test_disable_immediately_zeroes_and_discards_previous_speed(self):
        b=make_bridge()
        self.assertTrue(toggle(b,True).success)
        b.on_cmd_vel(command())
        response=toggle(b,False)
        self.assertTrue(response.success)
        self.assertFalse(json.loads(response.message)["enabled"])
        self.assertEqual(b.ser.frames[-1], N["FRAME_RELEASE"])
        b.on_cmd_vel(command())
        b.step()
        self.assertTrue(all(f in (N["FRAME_ZERO"],N["FRAME_RELEASE"]) for f in b.ser.frames))

    def test_enable_waits_for_fresh_command_not_old_target(self):
        b=make_bridge()
        toggle(b,True);b.on_cmd_vel(command())
        toggle(b,False);toggle(b,True)
        b.step()
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])
        b.on_cmd_vel(command())
        b.step()
        self.assertEqual(b.ser.frames[-1],N["encode_command"](0.1,0.2))

    def test_repeated_enable_also_clears_old_target(self):
        b=make_bridge()
        toggle(b,True);b.on_cmd_vel(command());toggle(b,True);b.step()
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])

    def test_feedback_reset_keeps_manual_inhibit(self):
        b=make_bridge();b.reset_feedback()
        self.assertFalse(b.motion_enabled)
        self.assertIsNone(b.last_cmd_at)

    def test_enable_refused_if_physical_feedback_not_ready(self):
        b=make_bridge();b.telemetry_status=0x18
        self.assertFalse(toggle(b,True).success)
        self.assertFalse(b.motion_enabled)

    def test_bluetooth_owner_is_not_overridden_by_uart_stop(self):
        b=make_bridge();b.owner=4
        self.assertTrue(toggle(b,False).success)
        b.step()
        self.assertFalse(b.ser.frames)
        self.assertFalse(b.motion_enabled)

    def test_generation_ack_matches_published_state(self):
        b=make_bridge()
        r=toggle(b,False)
        self.assertEqual(json.loads(r.message),b.states[-1])
        self.assertEqual(b.states[-1]["generation"],1)
        toggle(b,False)
        self.assertEqual(b.states[-1]["generation"],2)

    def test_zero_write_failure_still_leaves_gate_inhibited(self):
        b=make_bridge()
        b.ser.write=lambda f: (_ for _ in ()).throw(OSError("disconnected"))
        self.assertFalse(toggle(b,False).success)
        self.assertFalse(b.motion_enabled)
        self.assertIsNone(b.ser)

    def test_auxiliary_frames_and_timeout_exclude_drive(self):
        b = make_bridge()
        self.assertTrue(toggle(b, True).success)
        response = b.set_aux_control(SimpleNamespace(data=True), SimpleNamespace())
        self.assertTrue(response.success)
        epoch = dict(instance=b.motion_instance, generation=b.motion_generation)
        b.on_cmd_vel(command())
        self.assertIsNone(b.last_cmd_at)
        for payload, fields in [
            (dict(command="lift", direction=-1), (0, 0, 0, -1, 0)),
            (dict(command="gimbal_position", angle_mrad=-1200, speed_limit_crad_s=50),
             (0x22, 50, -1200, 0, 0)),
            (dict(command="gimbal_velocity", velocity_mrad_s=750), (0x23, 0, 750, 0, 0)),
        ]:
            b.on_aux_command(SimpleNamespace(data=json.dumps(dict(epoch, **payload))))
            b.step()
            frame = b.ser.frames[-1]
            self.assertTrue(N["check_frame"](frame, 11, 0x7B, 0x7D))
            self.assertEqual(struct.unpack(">BBhhh", frame[1:9]), fields)
        b.aux_at = time.monotonic() - 0.2
        b.step()
        self.assertEqual(b.ser.frames[-1], N["FRAME_ZERO"])
        self.assertTrue(b.aux_active)

    def test_auxiliary_rejects_old_epoch_and_stops_on_bluetooth_takeover(self):
        b = make_bridge()
        toggle(b, True)
        b.set_aux_control(SimpleNamespace(data=True), SimpleNamespace())
        payload = dict(instance=b.motion_instance, generation=b.motion_generation - 1,
                       command="lift", direction=1)
        b.on_aux_command(SimpleNamespace(data=json.dumps(payload)))
        b.step()
        self.assertEqual(b.ser.frames[-1], N["FRAME_ZERO"])
        payload["generation"] = b.motion_generation
        b.on_aux_command(SimpleNamespace(data=json.dumps(payload)))
        b.step()
        self.assertNotEqual(b.ser.frames[-1], N["FRAME_ZERO"])
        b.owner = 4
        count = len(b.ser.frames)
        b.step()
        self.assertEqual(len(b.ser.frames), count)
        self.assertFalse(b.motion_enabled)
        self.assertIsNone(b.aux_at)

    def test_startup_default_is_inhibited(self):
        tree=ast.parse(SOURCE.read_text(encoding="utf-8"))
        ctor=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=="__init__")
        assigns=[n for n in ast.walk(ctor) if isinstance(n,ast.Assign)]
        self.assertTrue(any(isinstance(t,ast.Attribute) and t.attr=="motion_enabled"
                            and isinstance(n.value,ast.Constant) and n.value.value is False
                            for n in assigns for t in n.targets))


    def test_queued_previous_epoch_is_rejected_after_stop_run(self):
        b=make_bridge()
        toggle(b,True)
        old={"instance":b.motion_instance,"generation":b.motion_generation,"vx":0.1,"wz":0.2}
        toggle(b,False);toggle(b,True)
        b.on_gated_command(SimpleNamespace(data=json.dumps(old)))
        b.step()
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])
        old["generation"]=b.motion_generation
        b.on_gated_command(SimpleNamespace(data=json.dumps(old)))
        b.step()
        self.assertEqual(b.ser.frames[-1],N["encode_command"](0.1,0.2))

    def test_old_process_and_malformed_commands_do_not_move(self):
        b=make_bridge();toggle(b,True)
        valid={"instance":b.motion_instance,"generation":b.motion_generation,"vx":0.1,"wz":0.2}
        for payload in [dict(valid,instance="b"*32),dict(valid,vx=float("nan")),
                        dict(valid,vx=True),dict(valid,extra=0),dict(valid,vx=10**1000)]:
            b.on_gated_command(SimpleNamespace(data=json.dumps(payload)))
            b.step()
            self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])

    def test_serial_unavailable_cannot_report_stop_confirmed(self):
        b=make_bridge();b.ser=None
        r=toggle(b,False)
        self.assertFalse(r.success)
        self.assertFalse(b.motion_enabled)


class ManualControlTest(unittest.TestCase):
    def manual(self, b, enable):
        return b.set_manual_control(SimpleNamespace(data=enable),
                                    SimpleNamespace(success=None, message=""))

    def packet(self, b):
        return SimpleNamespace(data=json.dumps(dict(instance=b.motion_instance,
            generation=b.motion_generation, vx=0.1, wz=0.2)))

    def test_navigation_stop_releases_uart_for_bluetooth(self):
        b=make_bridge();self.assertTrue(toggle(b,True).success)
        self.assertTrue(toggle(b,False).success);n=len(b.ser.frames)
        b.step();self.assertEqual(len(b.ser.frames),n)
        self.assertFalse(b.uart_requested)
        b.owner=4;b.update_ready(time.monotonic());b.step()
        self.assertEqual(len(b.ser.frames),n)

    def test_first_navigation_enable_completes_zero_only_handshake(self):
        b=make_bridge();b.owner=0;b.ready=False;b.uart_requested=False
        def receive(now):
            if b.ser.frames:
                b.owner=3;b.owner_at=b.telemetry_at=now
        b.read_serial=receive
        self.assertTrue(toggle(b,True).success)
        self.assertTrue(b.ser.frames)
        self.assertTrue(all(f==N["FRAME_ZERO"] for f in b.ser.frames))
        self.assertIsNone(b.last_cmd_at)

    def test_reconnect_requires_new_manual_enable(self):
        b=make_bridge();self.manual(b,True);generation=b.motion_generation
        b.reset_feedback()
        self.assertFalse(b.motion_enabled)
        self.assertGreater(b.motion_generation,generation)

    def test_idle_uart_does_not_claim_or_send_zeros(self):
        b=make_bridge();b.uart_requested=False;b.owner=0;b.step()
        self.assertEqual(b.ser.frames, [])

    def test_release_stops_then_relinquishes_and_never_reclaims(self):
        b=make_bridge();self.manual(b,True)
        b.on_manual_command(self.packet(b));self.manual(b,False)
        self.assertEqual(b.ser.frames, [N["FRAME_ZERO"], N["FRAME_RELEASE"]])
        b.step();self.assertEqual(len(b.ser.frames),2)
        self.assertFalse(b.motion_enabled);self.assertFalse(b.uart_requested)

    def test_manual_and_navigation_inputs_are_exclusive(self):
        b=make_bridge();self.assertTrue(self.manual(b,True).success)
        b.on_gated_command(self.packet(b));self.assertIsNone(b.last_cmd_at)
        self.assertFalse(toggle(b,True).success)
        b.on_manual_command(self.packet(b));self.assertIsNotNone(b.last_cmd_at)
        self.manual(b,False);b.on_manual_command(self.packet(b))
        self.assertIsNone(b.last_cmd_at)

    def test_short_manual_gap_stops_without_releasing_session(self):
        b=make_bridge();self.manual(b,True)
        b.on_manual_command(self.packet(b))
        generation=b.motion_generation
        b.manual_last_cmd_at=b.last_cmd_at=time.monotonic()-0.36
        b.step()
        self.assertTrue(b.manual_active);self.assertTrue(b.uart_requested)
        self.assertTrue(b.motion_enabled)
        self.assertEqual(b.motion_generation,generation)
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])
        self.assertIsNone(b.last_cmd_at)
        # Fresh zero heartbeats never replay the expired movement.
        b.step();self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])

    def test_manual_watchdog_releases_without_gateway(self):
        b=make_bridge();self.manual(b,True);old=self.packet(b)
        generation=b.motion_generation
        b.manual_last_cmd_at=time.monotonic()-1.51;b.step()
        self.assertFalse(b.manual_active);self.assertFalse(b.uart_requested)
        self.assertFalse(b.motion_enabled)
        self.assertGreater(b.motion_generation,generation)
        self.assertEqual(b.ser.frames[-1],N["FRAME_RELEASE"])
        self.manual(b,True);b.on_manual_command(old);b.step()
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])

    def test_stale_feedback_still_inhibits_before_session_deadline(self):
        b=make_bridge();self.manual(b,True);old=self.packet(b)
        b.on_manual_command(old)
        generation=b.motion_generation
        b.owner_at=b.telemetry_at=time.monotonic()-0.51
        b.step()
        self.assertFalse(b.motion_enabled)
        self.assertFalse(b.ready)
        self.assertGreater(b.motion_generation,generation)
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])

    def test_initial_acquisition_keeps_original_handshake_window(self):
        b=make_bridge();b.owner=0;b.ready=False
        self.assertFalse(self.manual(b,True).success)
        b.manual_last_cmd_at=time.monotonic()-1.6;b.step()
        self.assertTrue(b.manual_active);self.assertTrue(b.uart_requested)
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])
        b.manual_last_cmd_at=time.monotonic()-2.51;b.step()
        self.assertFalse(b.manual_active);self.assertFalse(b.uart_requested)

    def navigation_release_packet(self, b, **updates):
        data=dict(instance=b.motion_instance,generation=b.motion_generation)
        data.update(updates)
        return SimpleNamespace(data=json.dumps(data))

    def test_navigation_release_current_epoch_stops_and_relinquishes(self):
        b=make_bridge();toggle(b,True)
        packet=self.navigation_release_packet(b)
        generation=b.motion_generation
        b.on_navigation_release(packet)
        self.assertFalse(b.motion_enabled);self.assertFalse(b.uart_requested)
        self.assertGreater(b.motion_generation,generation)
        self.assertEqual(b.ser.frames[-2:],[N["FRAME_ZERO"],N["FRAME_RELEASE"]])
        count=len(b.ser.frames)
        b.on_navigation_release(packet);b.step()
        self.assertEqual(len(b.ser.frames),count)

    def test_navigation_release_old_goal_cannot_release_new_navigation_epoch(self):
        b=make_bridge();toggle(b,True)
        old=self.navigation_release_packet(b)
        toggle(b,False);toggle(b,True)
        generation=b.motion_generation;count=len(b.ser.frames)
        b.on_navigation_release(old)
        self.assertTrue(b.motion_enabled);self.assertTrue(b.uart_requested)
        self.assertEqual(b.motion_generation,generation)
        self.assertEqual(len(b.ser.frames),count)

    def test_navigation_release_never_releases_manual_even_matching_epoch(self):
        b=make_bridge();self.manual(b,True)
        packet=self.navigation_release_packet(b)
        generation=b.motion_generation;count=len(b.ser.frames)
        b.on_navigation_release(packet)
        self.assertTrue(b.manual_active);self.assertTrue(b.motion_enabled)
        self.assertEqual(b.motion_generation,generation)
        self.assertEqual(len(b.ser.frames),count)

    def test_navigation_release_rejects_wrong_instance_and_malformed_payloads(self):
        b=make_bridge();toggle(b,True)
        generation=b.motion_generation;count=len(b.ser.frames)
        bad=[self.navigation_release_packet(b,instance="b"*32),
             self.navigation_release_packet(b,generation=True),
             self.navigation_release_packet(b,generation=-1),
             self.navigation_release_packet(b,extra=0),
             SimpleNamespace(data="not json"),SimpleNamespace(data="[]")]
        for packet in bad:
            b.on_navigation_release(packet)
            self.assertTrue(b.motion_enabled)
            self.assertEqual(b.motion_generation,generation)
            self.assertEqual(len(b.ser.frames),count)

    def test_navigation_release_does_not_write_over_bluetooth_owner(self):
        b=make_bridge();b.owner=4
        b.on_navigation_release(self.navigation_release_packet(b))
        b.step();self.assertEqual(b.ser.frames,[])
        self.assertFalse(b.uart_requested)

    def test_bluetooth_cannot_be_taken_over_by_manual_claim(self):
        b=make_bridge();b.owner=4
        self.assertFalse(self.manual(b,True).success)
        b.step();self.assertFalse(b.ser.frames)

    def test_acquisition_sends_zero_only_until_hardware_ready(self):
        b=make_bridge();b.owner=0
        self.assertFalse(self.manual(b,True).success)
        b.on_manual_command(self.packet(b));b.step()
        self.assertEqual(b.ser.frames,[N["FRAME_ZERO"]])
        b.owner=3;b.owner_at=b.telemetry_at=time.monotonic();b.update_ready(time.monotonic())
        self.assertTrue(self.manual(b,True).success)
        b.step();self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])

    def test_physical_disable_invalidates_epoch_and_requires_reclaim(self):
        b=make_bridge();self.manual(b,True);packet=self.packet(b)
        b.telemetry_status=0x18;b.update_ready(time.monotonic())
        self.assertFalse(b.motion_enabled)
        b.telemetry_status=0x21;b.update_ready(time.monotonic())
        b.on_manual_command(packet);b.step()
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])
        self.assertFalse(b.motion_enabled)

    def test_released_old_epoch_cannot_move_new_controller(self):
        b=make_bridge();self.manual(b,True);old=self.packet(b)
        self.manual(b,False);self.manual(b,True)
        b.on_manual_command(old);b.step()
        self.assertEqual(b.ser.frames[-1],N["FRAME_ZERO"])


if __name__=="__main__":
    unittest.main()
