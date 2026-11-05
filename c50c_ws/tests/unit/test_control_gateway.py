#!/usr/bin/env python3
"""Offline browser/ROS boundary regression; never opens serial or actual ROS."""
import asyncio
import importlib.util
import json
import math
import re
import shutil
import subprocess
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

MODULE = Path(__file__).resolve().parents[2] / "src/c50c_chassis_bridge/c50c_chassis_bridge/control_gateway.py"
spec = importlib.util.spec_from_file_location("control_gateway", MODULE)
gateway = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gateway)
EPOCH = {"instance": "a" * 32, "generation": 2, "enabled": True, "ready": True}


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.session = gateway.ControlSession(lambda: self.now)
        self.session.claim(EPOCH)
        self.lease = self.session.issue_lease()

    def cmd(self, **changes):
        data = {"type": "cmd", "seq": 1, "vx": 150, "wz": -400, "lease": self.lease}
        data.update(changes)
        return data

    def test_units_and_epoch(self):
        self.assertEqual(self.session.command(self.cmd()),
                         dict(instance="a" * 32, generation=2, vx=.15, wz=-.4))

    def test_manual_500_mmps_is_accepted_and_converted(self):
        self.assertEqual(self.session.command(self.cmd(vx=500))["vx"],0.5)

    def test_manual_800_mradps_is_accepted_and_converted(self):
        self.assertEqual(self.session.command(self.cmd(wz=800))["wz"],0.8)

    def test_replay_is_rejected(self):
        self.session.command(self.cmd())
        with self.assertRaises(ValueError):
            self.session.command(self.cmd())

    def test_nonfinite_bool_and_overspeed_rejected(self):
        for field, value in (("vx", math.nan), ("wz", math.inf), ("vx", True),
                             ("vx", 501), ("wz", -801), ("seq", True), ("seq", -1)):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                self.session.command(self.cmd(**{field: value}))

    def test_lease_rejects_tcp_backlog_even_with_new_seq(self):
        self.now += .251
        self.session.last_command = self.now  # Pretend other current commands arrive.
        with self.assertRaises(ValueError):
            self.session.command(self.cmd())

    def test_expired_session_cannot_be_revived_with_fresh_lease(self):
        self.now += gateway.SESSION_TIMEOUT_SEC + .001
        self.lease = self.session.issue_lease()
        with self.assertRaises(ValueError):
            self.session.command(self.cmd())

    def test_short_pause_stops_but_fresh_lease_can_resume(self):
        self.session.command(self.cmd())
        self.now += .35
        self.assertTrue(self.session.needs_stop())
        self.assertFalse(self.session.expired())
        with self.assertRaises(gateway.StaleCommand):
            self.session.command(self.cmd(seq=2))
        self.lease = self.session.issue_lease()
        self.assertEqual(self.session.command(self.cmd(seq=2))["vx"], .15)
        self.assertFalse(self.session.needs_stop())

    def test_unknown_lease_rejected(self):
        with self.assertRaises(ValueError):
            self.session.command(self.cmd(lease="unknown"))

    def test_epoch_disable_or_change_invalidates(self):
        self.assertTrue(self.session.compatible(EPOCH, self.now))
        for changes in ({"enabled": False}, {"ready": False}, {"generation": 3}, {"instance": "b" * 32}):
            self.assertFalse(self.session.compatible(dict(EPOCH, **changes), self.now))
        self.assertFalse(self.session.compatible(EPOCH, self.now - 3))

    def test_reset_discards_epoch_and_lease(self):
        self.session.reset()
        with self.assertRaises(ValueError):
            self.session.command(self.cmd())

    def test_unready_claim_rejected(self):
        for changes in ({"ready": False}, {"enabled": False}, {"generation": True}):
            with self.assertRaises(ValueError):
                self.session.claim(dict(EPOCH, **changes))


class FakeBridge:
    def __init__(self):
        self.frames = []
        self.toggles = []
        self.epoch = dict(EPOCH)
        self.fresh = True
        self.release_success = True

    async def set_manual(self, enabled):
        self.toggles.append(enabled)
        if not enabled:
            self.epoch["enabled"] = False
            return self.release_success
        self.epoch = dict(EPOCH)
        return dict(self.epoch)

    def snapshot(self):
        now = time.monotonic()
        return {"fresh": self.fresh, "ready": True, "owner": 3}, now, dict(self.epoch), now

    def publish(self, frame):
        self.frames.append(frame)


class ServiceRaceTests(unittest.IsolatedAsyncioTestCase):
    async def test_late_enable_cleanup_blocks_next_claim_until_false_ack(self):
        bridge = gateway.RosBridge.__new__(gateway.RosBridge)
        bridge.lock = threading.Lock()
        bridge.pending_cleanup = 0
        bridge.SetBool = SimpleNamespace(Request=lambda: SimpleNamespace(data=False))
        calls = []

        def call(request):
            future = asyncio.get_running_loop().create_future()
            calls.append((request.data, future))
            return future
        bridge.client = SimpleNamespace(service_is_ready=lambda: True, call_async=call)
        with self.assertRaises(asyncio.TimeoutError):
            await bridge.set_manual(True)
        self.assertEqual(bridge.pending_cleanup, 1)

        # An immediate false ack cannot clear a still-in-flight old true.
        stop = asyncio.create_task(bridge.set_manual(False))
        await asyncio.sleep(0)
        calls[1][1].set_result(SimpleNamespace(success=True, message=""))
        self.assertFalse(await stop)

        # Old true completes late; its compensating false must settle too.
        calls[0][1].set_result(SimpleNamespace(success=True, message=json.dumps(EPOCH)))
        await asyncio.sleep(0)
        self.assertEqual([enabled for enabled, _ in calls], [True, False, False])
        self.assertEqual(bridge.pending_cleanup, 1)
        calls[2][1].set_result(SimpleNamespace(success=True, message=""))
        await asyncio.sleep(0)
        self.assertEqual(bridge.pending_cleanup, 0)

        # Only a new, confirmed false permits the gateway to clear its latch.
        stop = asyncio.create_task(bridge.set_manual(False))
        await asyncio.sleep(0)
        calls[3][1].set_result(SimpleNamespace(success=True, message=""))
        self.assertTrue(await stop)

    async def test_old_websocket_cleanup_never_touches_new_owner(self):
        bridge = FakeBridge()
        web = gateway.Gateway(bridge, "test-only-0123456789", [], "/unused")
        old, new = object(), object()
        web.owner = new
        web.release_required = True
        web.session.claim(EPOCH)
        await web.release(old)
        self.assertEqual(bridge.toggles, [])
        self.assertIsNotNone(web.session.epoch)


try:
    from aiohttp import WSMsgType, WSServerHandshakeError
    from aiohttp.test_utils import TestServer, TestClient
    AIOHTTP = True
except ImportError:
    AIOHTTP = False


@unittest.skipUnless(AIOHTTP, "install python3-aiohttp for offline HTTP/WebSocket tests")
class WebTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.bridge = FakeBridge()
        self.temp = tempfile.TemporaryDirectory()
        self.page = Path(self.temp.name) / "index.html"
        self.page.write_text("<h1>control</h1>")
        self.gateway = gateway.Gateway(self.bridge, "test-only-0123456789", ["http://test"], self.page)
        self.client = TestClient(TestServer(self.gateway.app()))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        self.temp.cleanup()

    async def connect(self, token="test-only-0123456789"):
        ws = await self.client.ws_connect("/ws", headers={"Origin": "http://test"})
        await ws.send_json({"type": "auth", "token": token})
        return ws

    async def next_type(self, ws, kind):
        for _ in range(24):
            msg = await asyncio.wait_for(ws.receive(), 1)
            if msg.type != WSMsgType.TEXT:
                return None
            data = json.loads(msg.data)
            if data["type"] == kind:
                return data
        self.fail("Expected message " + kind)

    async def claim(self, ws):
        self.assertEqual((await self.next_type(ws, "hello"))["type"], "hello")
        await ws.send_json({"type": "claim"})
        return await self.next_type(ws, "claimed")

    async def test_origin_rejected_before_websocket(self):
        with self.assertRaises(WSServerHandshakeError):
            await self.client.ws_connect("/ws", headers={"Origin": "http://evil"})
        self.assertEqual(self.bridge.toggles, [])

    async def test_auth_failure_never_touches_ros(self):
        ws = await self.connect("wrong")
        self.assertIsNone(await self.next_type(ws, "hello"))
        self.assertEqual(self.bridge.toggles, [])

    async def test_second_client_cannot_take_over(self):
        one = await self.connect()
        await self.claim(one)
        two = await self.connect()
        self.assertIsNotNone(await self.next_type(two, "error"))
        self.assertEqual(self.bridge.toggles, [True])

    async def test_released_idle_socket_can_be_replaced(self):
        one = await self.connect()
        await self.claim(one)
        await one.send_json({"type": "release"})
        self.assertTrue((await self.next_type(one, "released"))["confirmed"])
        two = await self.connect()
        await self.claim(two)
        await asyncio.sleep(.025)
        self.assertIsNotNone(self.gateway.session.epoch)
        self.assertEqual(self.bridge.toggles, [True, False, True])

    async def test_unconfirmed_release_still_blocks_replacement(self):
        one = await self.connect()
        await self.claim(one)
        self.bridge.release_success = False
        await one.send_json({"type": "release"})
        self.assertFalse((await self.next_type(one, "released"))["confirmed"])
        two = await self.connect()
        self.assertEqual((await self.next_type(two, "error"))["message"], "已有设备连接")

    async def test_claim_command_release_and_no_replay(self):
        ws = await self.connect()
        claimed = await self.claim(ws)
        await ws.send_json({"type": "cmd", "seq": 1, "vx": 100, "wz": 200, "lease": claimed["lease"]})
        await asyncio.sleep(.025)
        self.assertEqual(self.bridge.frames[-1]["vx"], .1)
        await ws.send_json({"type": "release"})
        self.assertTrue((await self.next_type(ws, "released"))["confirmed"])
        self.assertEqual(self.bridge.frames[-1]["vx"], 0)
        count = len(self.bridge.frames)
        await asyncio.sleep(.15)
        self.assertEqual(len(self.bridge.frames), count)

    async def test_disconnect_publishes_zero_and_releases(self):
        ws = await self.connect()
        await self.claim(ws)
        await ws.close()
        await asyncio.sleep(.025)
        self.assertEqual(self.bridge.frames[-1]["vx"], 0)
        self.assertFalse(self.bridge.toggles[-1])
        self.assertIsNone(self.gateway.owner)

    async def test_deadman_releases_without_any_command(self):
        ws = await self.connect()
        await self.claim(ws)
        self.assertIsNotNone(await self.next_type(ws, "error"))
        self.assertFalse(self.bridge.toggles[-1])
        self.assertIsNone(self.gateway.session.epoch)

    async def test_short_network_gap_zeroes_without_release_then_accepts_fresh_input(self):
        ws = await self.connect()
        claimed = await self.claim(ws)
        await ws.send_json({"type": "cmd", "seq": 1, "vx": 100, "wz": 0, "lease": claimed["lease"]})
        await asyncio.sleep(.4)
        self.assertEqual(self.bridge.frames[-1]["vx"], 0)
        self.assertEqual(self.bridge.toggles, [True])
        # A queued expired packet is discarded; it cannot tear down the socket.
        await ws.send_json({"type": "cmd", "seq": 2, "vx": 100, "wz": 0, "lease": claimed["lease"]})
        await asyncio.sleep(.025)
        self.assertEqual(self.bridge.toggles, [True])
        latest = None
        while True:
            try:
                msg = await asyncio.wait_for(ws.receive(), .025)
            except asyncio.TimeoutError:
                break
            if msg.type == WSMsgType.TEXT:
                data = json.loads(msg.data)
                if data["type"] == "telemetry":
                    latest = data
        self.assertIsNotNone(latest)
        await ws.send_json({"type": "cmd", "seq": 3, "vx": 100, "wz": 0, "lease": latest["lease"]})
        await asyncio.sleep(.025)
        self.assertEqual(self.bridge.frames[-1]["vx"], .1)
        self.assertEqual(self.bridge.toggles, [True])

    async def test_epoch_disable_releases_without_reenable(self):
        ws = await self.connect()
        await self.claim(ws)
        self.bridge.epoch["enabled"] = False
        await self.next_type(ws, "error")
        await asyncio.sleep(.15)
        self.assertEqual(self.bridge.toggles, [True, False])

    async def test_stale_telemetry_releases(self):
        ws = await self.connect()
        await self.claim(ws)
        self.bridge.fresh = False
        await self.next_type(ws, "error")
        self.assertFalse(self.bridge.toggles[-1])

    async def test_bad_command_stops_existing_session(self):
        ws = await self.connect()
        await self.claim(ws)
        await ws.send_json({"type": "cmd", "seq": 1, "vx": 0, "wz": 0, "lease": 123})
        await self.next_type(ws, "error")
        self.assertFalse(self.bridge.toggles[-1])

    async def test_release_failure_not_reported_as_confirmed(self):
        ws = await self.connect()
        await self.claim(ws)
        self.bridge.release_success = False
        await ws.send_json({"type": "release"})
        self.assertFalse((await self.next_type(ws, "released"))["confirmed"])

    async def test_page_and_health_are_read_only(self):
        self.assertEqual((await self.client.get("/")).status, 200)
        self.assertEqual((await self.client.get("/health")).status, 200)
        self.assertEqual(self.bridge.toggles, [])



@unittest.skipUnless(shutil.which("node"), "node required for actual browser input regression")
class BrowserInputTests(unittest.TestCase):
    def test_short_lease_gap_preserves_hold_but_does_not_send_stale_input(self):
        page = MODULE.parents[1] / "web/index.html"
        source = page.read_text()
        script = re.search(r"<script>(.*?)</script>", source, re.S).group(1)
        syntax = subprocess.run(["node", "--check"], input=script, text=True, capture_output=True)
        self.assertEqual(syntax.returncode, 0, syntax.stderr)
        functions = "\n".join(next(line for line in source.splitlines()
                                    if line.startswith("function " + name + "("))
                              for name in ("canDrive", "clearGesture", "tickSend"))
        harness = """
var clock=100,connected=true,paused=false,claimed=true,ready=true,enabled=true,mode='nx',latestLease='x',latestLeaseAt=0,owner=3,ownerAt=0,statusByte=33,jx=0,jy=-1,keys={},heldPointer=7,stickOn=false,blePending=null,maxV=150,maxW=400,MAXV=500,MAXW=800,metricTarget={},sent=[];
function now(){return clock};function feedbackFresh(){return true};function clamp(x,a,b){return Math.max(a,Math.min(b,x))};function sendCommand(v,w){sent.push([v,w])};function $(x){return {style:{}}};var document={hidden:false,querySelectorAll:function(){return []}};
"""
        scenario = """
tickSend();clock=251;tickSend();
if(sent.length!==1||heldPointer!==7)throw Error('short jitter lost hold or sent stale input');
latestLeaseAt=260;clock=260;tickSend();
if(sent.length!==2||sent[1][0]!==150)throw Error('fresh held input did not resume');
document.hidden=true;tickSend();
if(heldPointer!==null||jy!==0)throw Error('background page retained movement');
"""
        result = subprocess.run(["node"], input=harness+functions+scenario,
                                text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
