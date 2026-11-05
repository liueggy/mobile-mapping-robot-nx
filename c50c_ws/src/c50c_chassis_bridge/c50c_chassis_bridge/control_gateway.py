#!/usr/bin/env python3
"""Authenticated browser teleoperation over the existing C50C ROS bridge.

No serial device is opened here. All times and lease ages are monotonic.
"""
import asyncio
import hmac
import json
import math
import os
from pathlib import Path
import secrets
import ssl
import threading
import time

LEASE_SEC = 0.25
SESSION_TIMEOUT_SEC = 1.5
WS_SEND_TIMEOUT_SEC = 0.5
DEFAULT_ORIGINS = ("http://192.168.31.50:8765,http://localhost:8765,"
                   "https://liueggy.github.io")


class StaleCommand(ValueError):
    """A delayed command must stop motion without tearing down a live socket."""


def parse_command(data, previous_seq):
    if not isinstance(data, dict) or set(data) != {"type", "seq", "vx", "wz", "lease"}:
        raise ValueError("控制指令无效")
    if data["type"] != "cmd" or type(data["seq"]) is not int or not 0 <= data["seq"] <= 2**53 - 1:
        raise ValueError("控制指令无效")
    if data["seq"] <= previous_seq:
        raise ValueError("控制指令已过期")
    for key, limit in (("vx", 500), ("wz", 800)):
        value = data[key]
        if type(value) not in (float, int) or not math.isfinite(value) or abs(value) > limit:
            raise ValueError("速度超出范围")
    if not isinstance(data["lease"], str):
        raise ValueError("控制指令已过期")
    return data["seq"], data["vx"] / 1000.0, data["wz"] / 1000.0


def valid_epoch(data):
    return (isinstance(data, dict) and type(data.get("generation")) is int
            and data["generation"] >= 0 and isinstance(data.get("instance"), str)
            and len(data["instance"]) == 32
            and all(c in "0123456789abcdef" for c in data["instance"])
            and type(data.get("enabled")) is bool and type(data.get("ready")) is bool)


class ControlSession:
    """Small testable state machine; never stores a speed for periodic replay."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.epoch = None
        self.last_command = None
        self.seq = -1
        self.leases = {}
        self.stop_sent = False

    def claim(self, epoch):
        if not valid_epoch(epoch) or not epoch["enabled"] or not epoch["ready"]:
            raise ValueError("底盘尚未就绪")
        self.epoch = dict(epoch)
        self.last_command = self.clock()
        self.seq = -1
        self.leases.clear()
        self.stop_sent = False

    def issue_lease(self):
        now = self.clock()
        self.leases = {key: at for key, at in self.leases.items() if now - at < LEASE_SEC}
        lease = secrets.token_hex(12)
        self.leases[lease] = now
        return lease

    def command(self, data):
        seq, vx, wz = parse_command(data, self.seq)
        now = self.clock()
        issued = self.leases.get(data["lease"])
        if self.epoch is None or issued is None or now - issued >= LEASE_SEC:
            raise StaleCommand("控制指令已过期")
        # An expired dead-man lease cannot be revived by late queued commands.
        if self.expired():
            raise ValueError("控制连接已超时")
        self.seq, self.last_command = seq, now
        self.stop_sent = False
        return self.frame(vx, wz)

    def frame(self, vx, wz):
        return {"instance": self.epoch["instance"], "generation": self.epoch["generation"],
                "vx": vx, "wz": wz}

    def expired(self):
        return self.last_command is None or self.clock() - self.last_command >= SESSION_TIMEOUT_SEC

    def needs_stop(self):
        return (self.last_command is not None
                and self.clock() - self.last_command >= LEASE_SEC
                and not self.stop_sent)

    def compatible(self, epoch, received):
        return (self.epoch is not None and valid_epoch(epoch)
                and self.clock() - received < 2.5 and epoch["enabled"] and epoch["ready"]
                and all(epoch[key] == self.epoch[key] for key in ("instance", "generation")))

    def reset(self):
        self.epoch = None
        self.leases.clear()
        self.last_command = None
        self.seq = -1


class RosBridge:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String
        from std_srvs.srv import SetBool
        self.rclpy, self.String, self.SetBool = rclpy, String, SetBool
        self.node = Node("c50c_control_web")
        self.pub = self.node.create_publisher(String, "/c50c/manual_cmd_vel", 1)
        self.client = self.node.create_client(SetBool, "/c50c/set_manual_control")
        self.lock = threading.Lock()
        self.pending_cleanup = 0
        self.telemetry, self.telemetry_at = {}, -math.inf
        self.epoch, self.epoch_at = {}, -math.inf
        self.subs = [self.node.create_subscription(String, "/c50c/telemetry", self.on_telemetry, 1),
                     self.node.create_subscription(String, "/c50c/motion_state", self.on_epoch, 1)]

    def on_telemetry(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            with self.lock:
                self.telemetry, self.telemetry_at = data, time.monotonic()
        except (ValueError, TypeError):
            pass

    def on_epoch(self, msg):
        try:
            data = json.loads(msg.data)
            if valid_epoch(data):
                with self.lock:
                    self.epoch, self.epoch_at = data, time.monotonic()
        except (ValueError, TypeError):
            pass

    def snapshot(self):
        with self.lock:
            return dict(self.telemetry), self.telemetry_at, dict(self.epoch), self.epoch_at

    def publish(self, frame):
        msg = self.String()
        msg.data = json.dumps(frame, allow_nan=False)
        self.pub.publish(msg)

    def release_late_claim(self, _future):
        # A timed-out true request might still execute. Queue a fresh false after
        # its completion; no command is ever published without a timely ack.
        request = self.SetBool.Request()
        request.data = False
        try:
            cleanup = self.client.call_async(request)

            def cleaned(future):
                try:
                    future.result()
                except Exception:
                    pass
                finally:
                    with self.lock:
                        self.pending_cleanup -= 1
            cleanup.add_done_callback(cleaned)
        except Exception:
            with self.lock:
                self.pending_cleanup -= 1

    async def set_manual(self, enabled):
        if not self.client.service_is_ready():
            raise RuntimeError("底盘连接不可用")
        request = self.SetBool.Request()
        request.data = enabled
        future = self.client.call_async(request)
        loop = asyncio.get_running_loop()
        result = loop.create_future()

        def done(ros_future):
            def deliver():
                if not result.done():
                    try:
                        result.set_result(ros_future.result())
                    except Exception as exc:
                        result.set_exception(exc)
            if not loop.is_closed():
                loop.call_soon_threadsafe(deliver)
        future.add_done_callback(done)
        try:
            response = await asyncio.wait_for(result, 0.6)
        except (asyncio.TimeoutError, asyncio.CancelledError):
            if enabled:
                with self.lock:
                    self.pending_cleanup += 1
                future.add_done_callback(self.release_late_claim)
            raise
        if response.success and enabled:
            epoch = json.loads(response.message)
            if not valid_epoch(epoch):
                raise RuntimeError("底盘状态无效")
            # Receipt of the service ack is an authoritative fresh epoch too.
            with self.lock:
                self.epoch, self.epoch_at = epoch, time.monotonic()
            return epoch
        with self.lock:
            pending = self.pending_cleanup
        # Do not admit another client while a timed-out true could still arrive
        # and its paired false cleanup could affect the new client's epoch.
        return bool(response.success) and pending == 0 if not enabled else False


class Gateway:
    def __init__(self, bridge, token, origins, page):
        if not token:
            raise ValueError("C50C_CONTROL_TOKEN must not be empty")
        self.bridge, self.token, self.origins, self.page = bridge, token, set(origins), Path(page)
        self.owner = None
        self.release_required = False
        self.session = ControlSession()
        self.lock = asyncio.Lock()

    async def release(self, ws):
        async with self.lock:
            if self.owner is not ws:
                return True
            if not self.release_required:
                return True
            try:
                if self.session.epoch is not None:
                    self.bridge.publish(self.session.frame(0.0, 0.0))
            except Exception:
                pass
            self.session.reset()
            try:
                confirmed = await self.bridge.set_manual(False) is not False
                self.release_required = not confirmed
                return confirmed
            except Exception:
                return False

    async def claim(self, ws):
        async with self.lock:
            if self.owner is not ws or self.session.epoch is not None or self.release_required:
                raise ValueError("请先释放控制")
            self.release_required = True
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                epoch = await asyncio.wait_for(self.bridge.set_manual(True),
                                               max(0.001, deadline - time.monotonic()))
                if epoch:
                    if ws.closed:
                        await self.bridge.set_manual(False)
                        raise ValueError("连接已断开")
                    self.session.claim(epoch)
                    return self.session.issue_lease()
                await asyncio.sleep(0.1)
            raise ValueError("底盘尚未就绪")

    async def websocket(self, request):
        from aiohttp import web, WSMsgType
        if request.headers.get("Origin") not in self.origins:
            raise web.HTTPForbidden(text="来源未获允许")
        ws = web.WebSocketResponse(max_msg_size=1024, heartbeat=10, compress=False)
        await ws.prepare(request)
        try:
            first = await asyncio.wait_for(ws.receive(), 5)
            if first.type != WSMsgType.TEXT:
                return ws
            auth = json.loads(first.data)
            if (not isinstance(auth, dict) or set(auth) != {"type", "token"}
                    or auth.get("type") != "auth" or not isinstance(auth.get("token"), str)
                    or not hmac.compare_digest(auth["token"].encode(), self.token.encode())):
                await ws.close(code=1008, message=b"Authentication failed")
                return ws
            previous = None
            async with self.lock:
                if self.owner is not None:
                    # A released, confirmed idle socket must not reserve the controller.
                    # Active or unconfirmed control remains exclusive.
                    if self.session.epoch is not None or self.release_required:
                        await ws.send_json({"type": "error", "message": "已有设备连接"})
                        return ws
                    previous = self.owner
                self.owner = ws
            if previous is not None and not previous.closed:
                await previous.close(code=1000, message=b"Idle session replaced")
            await ws.send_json({"type": "hello"})
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    break
                try:
                    data = json.loads(msg.data)
                    if data == {"type": "claim"}:
                        lease = await self.claim(ws)
                        await ws.send_json({"type": "claimed", "lease": lease})
                    elif data == {"type": "release"}:
                        released = await self.release(ws)
                        await ws.send_json({"type": "released", "confirmed": released})
                    elif isinstance(data, dict) and data.get("type") == "cmd":
                        async with self.lock:
                            if self.owner is not ws:
                                raise ValueError("连接已失效")
                            _, _, epoch, epoch_at = self.bridge.snapshot()
                            if not self.session.compatible(epoch, epoch_at):
                                raise ValueError("底盘控制已停止")
                            self.bridge.publish(self.session.command(data))
                    else:
                        raise ValueError("操作无效")
                except StaleCommand:
                    # Discard late input, immediately stop, then wait for a fresh lease.
                    if self.session.epoch is not None:
                        self.bridge.publish(self.session.frame(0.0, 0.0))
                        self.session.stop_sent = True
                except (ValueError, RuntimeError, asyncio.TimeoutError):
                    await self.release(ws)
                    await ws.send_json({"type": "error", "message": "控制已停止，请重新申请"})
        except (ValueError, asyncio.TimeoutError, ConnectionError, RuntimeError):
            pass
        finally:
            await self.release(ws)
            if self.owner is ws:
                self.owner = None
            await ws.close()
        return ws

    async def monitor(self, app):
        while True:
            await asyncio.sleep(0.1)
            ws = self.owner
            if ws is None:
                continue
            telemetry, at, epoch, epoch_at = self.bridge.snapshot()
            telemetry_fresh = bool(telemetry.get("fresh")) and time.monotonic() - at < 0.5
            reason = None
            if self.session.epoch is not None:
                now = time.monotonic()
                if self.session.expired():
                    age = now - self.session.last_command if self.session.last_command is not None else None
                    reason = ("COMMAND_TIMEOUT", f"有效指令中断{age:.3f}秒（上限{SESSION_TIMEOUT_SEC:.2f}秒）" if age is not None else "尚未收到有效指令")
                elif not telemetry_fresh:
                    reason = ("TELEMETRY_STALE", f"底盘遥测过期或无效，接收间隔{now-at:.3f}秒")
                elif not self.session.compatible(epoch, epoch_at):
                    reason = ("CONTROL_STATE_CHANGED", "底盘未就绪、输出被禁止或控制代次变化")
            if reason is None and self.session.epoch is not None and self.session.needs_stop():
                self.bridge.publish(self.session.frame(0.0, 0.0))
                self.session.stop_sent = True
            if reason is not None:
                import logging
                logging.getLogger(__name__).warning("manual control released: %s %s", *reason)
                await self.release(ws)
                if not ws.closed:
                    try:
                        await asyncio.wait_for(ws.send_json({"type": "error", "code": reason[0],
                            "message": reason[1] + "；已停车并释放控制，请确认原因后重新申请"}), WS_SEND_TIMEOUT_SEC)
                    except (ConnectionError, RuntimeError, asyncio.TimeoutError):
                        await ws.close()
            telemetry.update(type="telemetry", fresh=telemetry_fresh)
            if self.session.epoch is not None:
                telemetry["lease"] = self.session.issue_lease()
            if not ws.closed:
                try:
                    await asyncio.wait_for(ws.send_json(telemetry), WS_SEND_TIMEOUT_SEC)
                except (ConnectionError, RuntimeError, asyncio.TimeoutError):
                    await self.release(ws)
                    await ws.close()

    def app(self):
        from aiohttp import web
        app = web.Application(client_max_size=1024)

        async def index(request):
            if not self.page.is_file():
                raise web.HTTPServiceUnavailable(text="控制页面尚未安装")
            return web.FileResponse(self.page, headers={"Cache-Control": "no-store"})

        async def health(request):
            telemetry, at, _, _ = self.bridge.snapshot()
            return web.json_response({"ok": True, "telemetry_fresh": bool(telemetry.get("fresh"))
                                      and time.monotonic() - at < 0.5})

        async def lifecycle(app):
            task = asyncio.create_task(self.monitor(app))
            yield
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
            ws = self.owner
            if ws is not None:
                await self.release(ws)
                await ws.close()
        app.router.add_get("/", index)
        app.router.add_get("/health", health)
        app.router.add_get("/ws", self.websocket)
        app.cleanup_ctx.append(lifecycle)
        return app


def main(args=None):
    from aiohttp import web
    import rclpy
    token = os.environ.get("C50C_CONTROL_TOKEN", "")
    origins = [item.strip() for item in os.environ.get("C50C_CONTROL_ORIGINS", DEFAULT_ORIGINS).split(",") if item.strip()]
    if not token:
        raise SystemExit("Set C50C_CONTROL_TOKEN before starting")
    context = None
    cert, key = os.environ.get("C50C_CONTROL_TLS_CERT"), os.environ.get("C50C_CONTROL_TLS_KEY")
    if cert or key:
        if not cert or not key:
            raise SystemExit("Both TLS certificate and key are required")
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(cert, key)
    rclpy.init(args=args)
    bridge = RosBridge()
    gateway = Gateway(bridge, token, origins, os.environ.get("C50C_CONTROL_PAGE",
        "/home/a/c50c_ws/src/c50c_chassis_bridge/web/index.html"))
    thread = threading.Thread(target=rclpy.spin, args=(bridge.node,), daemon=True)
    thread.start()
    try:
        web.run_app(gateway.app(), host=os.environ.get("C50C_CONTROL_HOST", "0.0.0.0"),
                    port=int(os.environ.get("C50C_CONTROL_PORT", "8765")), ssl_context=context,
                    access_log=None)
    finally:
        rclpy.shutdown()
        thread.join(timeout=2)
        bridge.node.destroy_node()


if __name__ == "__main__":
    main()
