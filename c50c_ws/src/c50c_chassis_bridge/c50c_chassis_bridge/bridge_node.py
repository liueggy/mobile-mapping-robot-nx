#!/usr/bin/env python3
"""C50C STM32 USART3 <-> ROS 2 motion bridge.

Only publish nonzero motor commands when both fresh feedback streams confirm
UART3 ownership, armed state, physical enable and no faults. Never replay old
cmd_vel after reconnect/loss of ownership.

Firmware: https://github.com/liueggy/c50c-diff-chassis/tree/Eggy
"""

import json
import math
import uuid
import struct
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

try:
    import serial
except ImportError as exc:
    raise SystemExit("缺少 pyserial：sudo apt install python3-serial") from exc


FRAME_ZERO = bytes.fromhex("7b 00 00 00 00 00 00 00 00 7b 7d")
# Mode 0x10 means relinquish UART3 control to Bluetooth or another controller.
FRAME_RELEASE = bytes.fromhex("7b 10 00 00 00 00 00 00 00 6b 7d")
FAULT_MASK = 0x02 | 0x04 | 0x08 | 0x40 | 0x80
# Command freshness stops motion first; this longer deadline releases ownership.
MANUAL_SESSION_TIMEOUT_SEC = 1.5


def encode_command(vx: float, wz: float) -> bytes:
    """vx in m/s; wz in rad/s; 11-byte custom binary v1.2 frame."""
    if not (math.isfinite(vx) and math.isfinite(wz)):
        raise ValueError("non-finite /cmd_vel")
    if abs(vx) > 0.7 or abs(wz) > 1.0:
        raise ValueError("/cmd_vel out of firmware range")
    return encode_frame(0, 0, round(vx * 1000), 0, round(wz * 1000))


def encode_frame(mode: int, arg: int, x: int, y: int = 0, z: int = 0) -> bytes:
    body = bytes((0x7B, mode, arg)) + struct.pack(">hhh", x, y, z)
    return body + bytes((_xor(body), 0x7D))


def encode_aux_command(data: dict) -> bytes:
    command = data.get("command")
    fields = set(data) - {"instance", "generation", "command"}

    def integer(name, minimum, maximum):
        value = data[name]
        if type(value) is not int or not minimum <= value <= maximum:
            raise ValueError(f"invalid {name}")
        return value

    if command == "lift" and fields == {"direction"}:
        return encode_frame(0, 0, 0, integer("direction", -1, 1))
    if command == "gimbal_position" and fields == {"angle_mrad", "speed_limit_crad_s"}:
        return encode_frame(0x22, integer("speed_limit_crad_s", 0, 120),
                            integer("angle_mrad", -2950, 2950))
    if command == "gimbal_velocity" and fields == {"velocity_mrad_s"}:
        return encode_frame(0x23, 0, integer("velocity_mrad_s", -1200, 1200))
    if command == "stop" and not fields:
        return FRAME_ZERO
    raise ValueError("invalid auxiliary command")


def check_frame(frame: bytes, length: int, header: int, tail: int) -> bool:
    return (len(frame) == length and frame[0] == header and frame[-1] == tail
            and (frame[-2] == _xor(frame[:-2])))


def _xor(data: bytes) -> int:
    result = 0
    for b in data:
        result ^= b
    return result


class C50CBridge(Node):
    def __init__(self):
        super().__init__("c50c_cmd_vel_bridge")
        self.declare_parameter("port", "/dev/c50c_stm32")
        self.declare_parameter("cmd_topic", "/c50c/cmd_vel")
        self.declare_parameter("use_twist_stamped", False)
        self.declare_parameter("gated_cmd_topic", "/c50c/gated_cmd_vel")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("max_vx", 0.15)
        self.declare_parameter("manual_max_vx", 0.5)
        self.declare_parameter("max_wz", 0.5)
        self.declare_parameter("manual_max_wz", 0.8)
        self.declare_parameter("cmd_timeout_sec", 0.3)
        self.declare_parameter("feedback_timeout_sec", 0.5)
        self.declare_parameter("reconnect_sec", 2.0)

        self.port = str(self.get_parameter("port").value)
        self.baud = int(self.get_parameter("baud").value)
        self.max_vx = float(self.get_parameter("max_vx").value)
        self.manual_max_vx = float(self.get_parameter("manual_max_vx").value)
        if not math.isfinite(self.manual_max_vx) or not 0 < self.manual_max_vx <= 0.7:
            raise ValueError("manual_max_vx须为正有限数且不超过固件0.7 m/s")
        self.max_wz = float(self.get_parameter("max_wz").value)
        self.manual_max_wz = float(self.get_parameter("manual_max_wz").value)
        if not math.isfinite(self.manual_max_wz) or not 0 < self.manual_max_wz <= 1.0:
            raise ValueError("manual_max_wz须为正有限数且不超过固件1.0 rad/s")
        if (not math.isfinite(self.max_vx) or not 0 < self.max_vx <= 0.7
                or not math.isfinite(self.max_wz) or not 0 < self.max_wz <= 1.0):
            raise ValueError("max_vx/max_wz 必须为正有限数，且不超过固件 0.7 m/s、1.0 rad/s")
        self.cmd_topic = str(self.get_parameter("cmd_topic").value)
        self.use_twist_stamped = bool(self.get_parameter("use_twist_stamped").value)
        self.gated_cmd_topic = str(self.get_parameter("gated_cmd_topic").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout_sec").value)
        self.feedback_timeout = float(self.get_parameter("feedback_timeout_sec").value)
        self.reconnect_sec = float(self.get_parameter("reconnect_sec").value)
        if not self.port:
            raise ValueError("必须通过 --ros-args -p port:=/dev/... 指定实际串口")
        if self.cmd_timeout <= 0 or self.feedback_timeout <= 0 or self.reconnect_sec <= 0:
            raise ValueError("timeout/reconnect 参数必须大于零")

        # Default callback group serializes service, subscription and timer.
        # Manual inhibit is never cleared by serial reconnect or readiness changes.
        self.motion_enabled = False
        # Idle/released UART never competes with the Bluetooth controller.
        self.uart_requested = False
        self.manual_active = False
        self.aux_active = False
        self.aux_frame = FRAME_ZERO
        self.aux_at = None
        self.manual_last_cmd_at = None
        self.acc = self.gyro = None
        self.last_telemetry_publish = 0.0
        self.motion_generation = 0
        self.motion_instance = uuid.uuid4().hex
        self.motion_state_pub = self.create_publisher(String, "/c50c/motion_state", 10)
        self.motion_service = self.create_service(
            SetBool, "/c50c/set_motion_enabled", self.set_motion_enabled)
        self.manual_service = self.create_service(
            SetBool, "/c50c/set_manual_control", self.set_manual_control)
        self.manual_subscription = self.create_subscription(
            String, "/c50c/manual_cmd_vel", self.on_manual_command, 1)
        self.navigation_release_subscription = self.create_subscription(
            String, "/c50c/release_navigation", self.on_navigation_release, 10)
        self.aux_service = self.create_service(
            SetBool, "/c50c/set_aux_control", self.set_aux_control)
        self.aux_subscription = self.create_subscription(
            String, "/c50c/aux_cmd", self.on_aux_command, 1)
        self.telemetry_pub = self.create_publisher(String, "/c50c/telemetry", 1)
        self.ser = None
        self.rx = bytearray()
        self.owner: Optional[int] = None
        self.control_state: Optional[int] = None
        self.telemetry_status: Optional[int] = None
        self.left_wheel_mps: Optional[float] = None
        self.right_wheel_mps: Optional[float] = None
        self.voltage_v: Optional[float] = None
        self.owner_at = None
        self.telemetry_at = None
        self.ready = False
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.last_cmd_at = None
        self.next_reconnect_at = 0.0
        self.last_diagnostic_at = 0.0
        self.last_log_at = {}

        # Legacy Twist topic is diagnostic only; final actuator input requires an epoch.
        self.subscription = self.create_subscription(
            String, self.gated_cmd_topic, self.on_gated_command, 1)
        self.status_pub = self.create_publisher(String, "/c50c/bridge_status", 10)
        self.timer = self.create_timer(0.05, self.step)  # 20 Hz
        self.get_logger().info(
            f"C50C 速度桥接启动：{self.gated_cmd_topic} "
            f"(epoch-tagged JSON; startup inhibited) -> {self.port} @ {self.baud} baud")

    def warn_slow(self, key: str, msg: str, period: float = 5.0):
        now = time.monotonic()
        if now - self.last_log_at.get(key, -1e12) >= period:
            self.get_logger().warn(msg)
            self.last_log_at[key] = now

    def clear_cmd(self):
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.last_cmd_at = None
        self.aux_frame = FRAME_ZERO
        self.aux_at = None

    def set_aux_control(self, request, response):
        if (not self.motion_enabled or not self.uart_requested or self.manual_active
                or not self.ready or not self.is_ready(time.monotonic())):
            response.success = False
            response.message = "Acquire UART3 and enable the motion gate first"
            return response
        self.clear_cmd()
        try:
            self.write_frame(FRAME_ZERO)
        except (OSError, serial.SerialException) as exc:
            self.close_serial(str(exc))
            response.success = False
            response.message = "Serial stop unconfirmed"
            return response
        self.aux_active = bool(request.data)
        self.motion_generation += 1
        self.publish_motion_state()
        response.success = True
        response.message = json.dumps(self.motion_state())
        return response

    def on_aux_command(self, msg):
        now = time.monotonic()
        if (not self.aux_active or not self.motion_enabled or not self.uart_requested
                or self.manual_active or not self.ready or not self.is_ready(now)):
            return
        try:
            data = json.loads(msg.data)
            if (not isinstance(data, dict)
                    or data.get("instance") != self.motion_instance
                    or type(data.get("generation")) is not int
                    or data["generation"] != self.motion_generation):
                return
            frame = encode_aux_command(data)
        except (TypeError, ValueError, OverflowError):
            self.clear_cmd()
            return
        self.aux_frame = frame
        self.aux_at = now

    def on_manual_command(self, msg):
        if not self.manual_active:
            return
        self.accept_epoch_command(msg)
        if self.last_cmd_at is not None:
            self.manual_last_cmd_at = self.last_cmd_at

    def on_gated_command(self, msg):
        if self.manual_active or self.aux_active:
            return  # Only the selected control path may send motion.
        self.accept_epoch_command(msg)

    def on_navigation_release(self, msg):
        # This callback shares the default mutually-exclusive group with claims
        # and the serial timer. Validate and release in that same serialized turn.
        try:
            data = json.loads(msg.data)
            if (not isinstance(data, dict)
                    or set(data) != {"instance", "generation"}
                    or type(data["instance"]) is not str
                    or type(data["generation"]) is not int
                    or data["generation"] < 0
                    or data["instance"] != self.motion_instance
                    or data["generation"] != self.motion_generation):
                return
        except (TypeError, ValueError):
            return
        if self.manual_active:
            return  # A late navigation result must never stop a manual owner.
        self.release_uart()

    def accept_epoch_command(self, msg):
        try:
            data = json.loads(msg.data)
            if (not isinstance(data, dict)
                    or set(data) != {"instance", "generation", "vx", "wz"}
                    or data["instance"] != self.motion_instance
                    or type(data["generation"]) is not int
                    or data["generation"] != self.motion_generation
                    or any(type(data[k]) not in (int, float) or not math.isfinite(data[k])
                           for k in ("vx", "wz"))):
                raise ValueError("invalid or old C50C command epoch")
        except (TypeError, ValueError, OverflowError):
            self.clear_cmd()
            return
        command = Twist()
        command.linear.x, command.angular.z = float(data["vx"]), float(data["wz"])
        if self.use_twist_stamped:
            stamped = TwistStamped()
            stamped.twist = command
            command = stamped
        self.on_cmd_vel(command)

    def on_cmd_vel(self, msg):
        if self.use_twist_stamped:
            msg = msg.twist
        vals = (msg.linear.x, msg.linear.y, msg.linear.z,
                msg.angular.x, msg.angular.y, msg.angular.z)
        if (not all(math.isfinite(v) for v in vals)
                or abs(msg.linear.x) > 0.7 or abs(msg.angular.z) > 1.0
                or any(abs(v) > 1e-6 for v in (msg.linear.y, msg.linear.z,
                                               msg.angular.x, msg.angular.y))):
            self.clear_cmd()
            self.warn_slow("invalid_cmd", "拒绝非法 /cmd_vel：仅允许 linear.x±0.7 与 angular.z±1.0，其他轴为零")
            return
        # Deliberately discard commands received before the safety gate is READY.
        if self.aux_active:
            return
        if not self.motion_enabled or not self.ready:
            self.clear_cmd()
            return
        # Apply the software limit even for clients bypassing the relay.
        vx_limit = self.manual_max_vx if self.manual_active else self.max_vx
        self.target_vx = max(-vx_limit, min(vx_limit, msg.linear.x))
        wz_limit = self.manual_max_wz if self.manual_active else self.max_wz
        self.target_wz = max(-wz_limit, min(wz_limit, msg.angular.z))
        self.last_cmd_at = time.monotonic()

    def motion_state(self):
        return {"instance": self.motion_instance, "generation": self.motion_generation,
                "enabled": self.motion_enabled, "ready": self.ready,
                "aux_active": self.aux_active}

    def publish_motion_state(self):
        msg = String()
        msg.data = json.dumps(self.motion_state())
        self.motion_state_pub.publish(msg)

    def acquire_uart(self):
        """Bounded zero-only handshake, serialized with all node callbacks."""
        self.uart_requested = True
        end = time.monotonic() + 0.6
        try:
            while True:
                now = time.monotonic()
                if self.ser is None:
                    self.open_serial(now)
                if self.ser is not None:
                    self.read_serial(now)
                    self.update_ready(now)
                    if self.is_ready(now):
                        return True
                    if (self.owner == 4 and self.owner_at is not None
                            and now - self.owner_at < self.feedback_timeout):
                        return False  # Never take over an active Bluetooth owner.
                    self.write_frame(FRAME_ZERO)
                if now >= end:
                    return False
                time.sleep(0.02)
        except (OSError, serial.SerialException, ValueError) as exc:
            self.close_serial(str(exc))
            return False

    def set_motion_enabled(self, request, response):
        if request.data and self.manual_active:
            response.success = False
            response.message = "Manual controller owns the motion gate"
            return response
        if not request.data:
            response.success = self.release_uart()
            response.message = (json.dumps(self.motion_state()) if response.success
                                else "Inhibited and relinquished locally; serial stop unconfirmed")
            return response
        self.clear_cmd()
        self.motion_enabled = False
        self.aux_active = False
        if not self.acquire_uart():
            self.release_uart()
            response.success = False
            response.message = "C50C hardware is not ready; motion remains inhibited"
            return response
        self.motion_enabled = True
        self.motion_generation += 1
        self.publish_motion_state()
        response.success = True
        response.message = json.dumps(self.motion_state())
        return response

    def release_uart(self):
        self.aux_active = False
        self.motion_enabled = False
        self.manual_active = False
        self.manual_last_cmd_at = None
        self.uart_requested = False
        self.motion_generation += 1
        self.clear_cmd()
        confirmed = self.ser is not None
        try:
            if self.ser is not None and self.owner == 3:
                self.write_frame(FRAME_ZERO)
                self.write_frame(FRAME_RELEASE)
        except (OSError, serial.SerialException, ValueError) as exc:
            confirmed = False
            self.close_serial(str(exc))
        self.publish_motion_state()
        return confirmed

    def set_manual_control(self, request, response):
        if not request.data:
            response.success = self.release_uart()
            response.message = (json.dumps(self.motion_state()) if response.success
                                else "Inhibited and relinquished locally; serial stop unconfirmed")
            return response
        # Repeated requests only perform the initial acquisition handshake.
        if self.aux_active:
            response.success = False
            response.message = "Leave auxiliary control before acquiring manual control"
            return response
        if not self.manual_active:
            self.clear_cmd()
            self.motion_enabled = False
            self.motion_generation += 1
            self.manual_active = True
            self.uart_requested = True
            self.manual_last_cmd_at = time.monotonic()
        if not self.is_ready(time.monotonic()):
            response.success = False
            response.message = "Waiting for UART ownership and hardware readiness"
            return response
        if not self.motion_enabled:
            self.clear_cmd()
            self.motion_generation += 1
            self.motion_enabled = True
            self.manual_last_cmd_at = time.monotonic()
        self.publish_motion_state()
        response.success = True
        response.message = json.dumps(self.motion_state())
        return response

    def publish_telemetry(self, now):
        if now - self.last_telemetry_publish < 0.1:
            return
        self.last_telemetry_publish = now
        fresh = (self.telemetry_at is not None and self.owner_at is not None
                 and now - self.telemetry_at < self.feedback_timeout
                 and now - self.owner_at < self.feedback_timeout)
        msg = String()
        msg.data = json.dumps(dict(ready=self.ready, owner=self.owner,
            state=self.control_state, status=self.telemetry_status,
            voltage_v=self.voltage_v, left_mps=self.left_wheel_mps,
            right_mps=self.right_wheel_mps, acc=self.acc, gyro=self.gyro,
            fresh=fresh, enabled=self.motion_enabled), allow_nan=False)
        self.telemetry_pub.publish(msg)

    def reset_feedback(self):
        if self.aux_active:
            self.motion_enabled = False
            self.motion_generation += 1
        if self.manual_active and self.motion_enabled:
            self.motion_enabled = False
            self.motion_generation += 1
        self.rx.clear()
        self.owner = self.control_state = self.telemetry_status = None
        self.owner_at = self.telemetry_at = None
        self.ready = False
        self.clear_cmd()

    def open_serial(self, now: float):
        if self.ser is not None or now < self.next_reconnect_at:
            return
        self.next_reconnect_at = now + self.reconnect_sec
        try:
            # Open after setting DTR/RTS low, which helps avoid some USB-UART resets.
            s = serial.Serial(port=None, baudrate=self.baud, bytesize=8,
                              parity="N", stopbits=1, timeout=0,
                              write_timeout=0.05, exclusive=True)
            s.dtr = False
            s.rts = False
            s.port = self.port
            s.open()
            self.ser = s
            self.reset_feedback()
            self.get_logger().info(f"串口已打开：{self.port}")
        except (OSError, serial.SerialException, ValueError) as exc:
            self.warn_slow("serial_open", f"串口打开失败（将重试）：{exc}")

    def close_serial(self, reason: str):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.reset_feedback()
        self.next_reconnect_at = time.monotonic() + self.reconnect_sec
        self.warn_slow("serial_lost", f"串口断开：{reason}")

    def parse_stream(self, now: float):
        # Serial is a byte stream: frames may be split or concatenated.
        while self.rx:
            if self.rx[0] == 0x5A:
                n, tail = 22, 0xA5
            elif self.rx[0] == 0x5B:
                n, tail = 6, 0xA6
            else:
                del self.rx[0]
                continue
            if len(self.rx) < n:
                break
            frame = bytes(self.rx[:n])
            if not check_frame(frame, n, frame[0], tail):
                del self.rx[0]
                continue
            del self.rx[:n]
            if n == 6:
                if frame[1] == 1 and frame[2] in (0, 3, 4) and frame[3] in range(5):
                    self.owner = frame[2]
                    self.control_state = frame[3]
                    self.owner_at = now
            else:
                self.telemetry_status = frame[1]
                left, right, mv = struct.unpack(">hhH", frame[2:8])
                self.left_wheel_mps = left / 1000.0
                self.right_wheel_mps = right / 1000.0
                self.voltage_v = mv / 1000.0
                self.acc = list(struct.unpack(">hhh", frame[8:14]))
                self.gyro = list(struct.unpack(">hhh", frame[14:20]))
                self.telemetry_at = now
        # Bound memory even in the presence of noise or malformed packets.
        if len(self.rx) > 1024:
            self.rx = self.rx[-32:]

    def read_serial(self, now: float):
        assert self.ser is not None
        count = min(max(self.ser.in_waiting, 1), 4096)
        data = self.ser.read(count)
        if data:
            self.rx.extend(data)
            self.parse_stream(now)

    def is_ready(self, now: float) -> bool:
        if self.ser is None or self.owner_at is None or self.telemetry_at is None:
            return False
        if now - self.owner_at >= self.feedback_timeout:
            return False
        if now - self.telemetry_at >= self.feedback_timeout:
            return False
        status = self.telemetry_status
        return (self.owner == 3 and self.control_state == 1 and status is not None
                and bool(status & 0x01) and bool(status & 0x20)
                and not (status & FAULT_MASK))

    def update_ready(self, now: float):
        new_ready = self.is_ready(now)
        if new_ready == self.ready:
            return
        self.ready = new_ready
        # Safety transition always clears the old speed. A subsequent fresh
        # /cmd_vel is necessary even when transitioning into READY.
        self.clear_cmd()
        if new_ready:
            self.get_logger().info("底盘已就绪：owner=USART3、解锁、使能且双回传正常")
        else:
            if (self.manual_active or self.aux_active) and self.motion_enabled:
                self.motion_enabled = False
                self.motion_generation += 1
                self.publish_motion_state()
            self.get_logger().warn("底盘不再就绪：清除旧速度，暂停发送非零指令")

    def write_frame(self, frame: bytes):
        assert self.ser is not None
        written = self.ser.write(frame)
        if written != len(frame):
            raise serial.SerialTimeoutException("serial short write")

    def publish_diagnostics(self, now: float):
        if now - self.last_diagnostic_at < 1.0:
            return
        self.last_diagnostic_at = now
        self.publish_motion_state()
        msg = String()
        status = self.telemetry_status
        msg.data = (f"ready={int(self.ready)} port={self.port} "
                    f"owner={self.owner} state={self.control_state} "
                    f"status={('0x%02X' % status) if status is not None else 'none'} "
                    f"voltage_v={self.voltage_v} "
                    f"wheel_mps=({self.left_wheel_mps},{self.right_wheel_mps})")
        self.status_pub.publish(msg)

    def step(self):
        now = time.monotonic()
        if (self.manual_active and self.manual_last_cmd_at is not None
                and now - self.manual_last_cmd_at > (
                    MANUAL_SESSION_TIMEOUT_SEC if self.motion_enabled else 2.5)):
            self.release_uart()  # Independent of the network gateway process.
        self.open_serial(now)
        if self.ser is None:
            self.publish_telemetry(now)
            self.publish_diagnostics(now)
            return
        try:
            self.read_serial(now)
            self.update_ready(now)
            # Bluetooth owns the chassis: do not send UART3 zero heartbeats,
            # which would otherwise keep competing for control.
            if not self.uart_requested:
                self.clear_cmd()
            elif (self.owner == 4 and self.owner_at is not None
                    and now - self.owner_at < self.feedback_timeout):
                self.clear_cmd()
            elif not self.motion_enabled:
                self.clear_cmd()
                self.write_frame(FRAME_ZERO)
            elif self.aux_active:
                if self.ready and self.aux_at is not None and now - self.aux_at < 0.15:
                    self.write_frame(self.aux_frame)
                else:
                    self.clear_cmd()
                    self.write_frame(FRAME_ZERO)
            elif (self.ready and self.last_cmd_at is not None
                  and now - self.last_cmd_at < self.cmd_timeout):
                self.write_frame(encode_command(self.target_vx, self.target_wz))
            else:
                self.clear_cmd()
                self.write_frame(FRAME_ZERO)
        except (OSError, serial.SerialException, ValueError) as exc:
            self.close_serial(str(exc))
        self.publish_telemetry(now)
        self.publish_diagnostics(now)

    def shutdown(self):
        if self.ser is None:
            return
        try:
            # Do not interfere with an existing Bluetooth owner.
            if self.owner == 3:
                for _ in range(3):
                    self.write_frame(FRAME_ZERO)
                    time.sleep(0.05)
                self.write_frame(FRAME_RELEASE)
        except (OSError, serial.SerialException):
            pass
        finally:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = C50CBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
