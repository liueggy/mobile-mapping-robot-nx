"""ROS transport integration with fake UART and remapped private endpoints only."""
import json
import asyncio
import threading
import tempfile
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"src/c50c_chassis_bridge"))
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import SetBool
from c50c_chassis_bridge.bridge_node import C50CBridge, FRAME_ZERO, FRAME_RELEASE, encode_command


class FakeUartBridge(C50CBridge):
    def __init__(self):
        self.frames=[]
        super().__init__()
    def open_serial(self,now):
        if self.ser is None:
            self.ser=object()
    def read_serial(self,now):
        self.owner,self.control_state,self.telemetry_status=3,1,0x21
        self.owner_at=self.telemetry_at=now
        self.voltage_v=24.0
        self.left_wheel_mps=self.right_wheel_mps=0.0
        self.acc=self.gyro=[0,0,0]
    def write_frame(self,frame):
        self.frames.append(frame)


def main():
    rclpy.init(args=["--ros-args",
        "-p","gated_cmd_topic:=/nx_gate_check/gated_cmd_vel",
        "-r","/c50c/release_navigation:=/nx_gate_check/release_navigation",
        "-r","/c50c/set_motion_enabled:=/nx_gate_check/set_motion_enabled",
        "-r","/c50c/motion_state:=/nx_gate_check/motion_state",
        "-r","/c50c/bridge_status:=/nx_gate_check/bridge_status"])
    bridge=FakeUartBridge()
    client_node=Node("nx_gate_transport_check")
    executor=SingleThreadedExecutor()
    executor.add_node(bridge);executor.add_node(client_node)
    client=client_node.create_client(SetBool,"/nx_gate_check/set_motion_enabled")
    pub=client_node.create_publisher(String,"/nx_gate_check/gated_cmd_vel",1)
    release_pub=client_node.create_publisher(String,"/nx_gate_check/release_navigation",10)
    states=[]
    client_node.create_subscription(String,"/nx_gate_check/motion_state",
                                    lambda m:states.append(json.loads(m.data)),10)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:executor.spin_once(timeout_sec=0.02)
    def toggle(enabled):
        request=SetBool.Request();request.data=enabled
        future=client.call_async(request)
        end=time.monotonic()+3
        while not future.done() and time.monotonic()<end:executor.spin_once(timeout_sec=0.02)
        assert future.done() and future.result().success
        ack=json.loads(future.result().message)
        spin(0.1)
        assert any(all(s[k]==ack[k] for k in ("instance","generation","enabled")) for s in states)
        return ack
    def send(state):
        msg=String()
        msg.data=json.dumps(dict(instance=state["instance"],generation=state["generation"],vx=0.1,wz=0.2))
        pub.publish(msg);spin(0.15)
    try:
        spin(1.2)
        assert not bridge.frames  # Startup no longer claims UART with zero heartbeats.
        old=toggle(True)
        send(old)
        assert encode_command(0.1,0.2) in bridge.frames
        toggle(False)
        marker=len(bridge.frames);send(old)
        assert all(f==FRAME_ZERO for f in bridge.frames[marker:])
        new=toggle(True)
        marker=len(bridge.frames);send(old)
        assert bridge.frames[marker:] and all(f==FRAME_ZERO for f in bridge.frames[marker:])
        send(new)
        assert bridge.frames[-1]==encode_command(0.1,0.2)
        release=String()
        release.data=json.dumps({k:old[k] for k in ("instance","generation")})
        release_pub.publish(release);spin(.15)
        assert bridge.motion_enabled  # Delayed old route cannot release the new epoch.
        release.data=json.dumps({k:new[k] for k in ("instance","generation")})
        release_pub.publish(release);spin(.15)
        assert not bridge.motion_enabled and bridge.frames[-1]==FRAME_RELEASE
        toggle(False)
        print("ROS integration passed: default inhibit, enable, immediate zero, disabled rejection, old epoch rejection, fresh epoch accepted; fake UART only.")
    finally:
        bridge.shutdown()
        executor.remove_node(bridge);executor.remove_node(client_node)
        bridge.destroy_node();client_node.destroy_node();executor.shutdown();rclpy.shutdown()


def gateway_transport():
    """Real local WebSocket -> real ROS -> overridden fake UART, domain 93 only."""
    from aiohttp.test_utils import TestServer, TestClient
    from c50c_chassis_bridge.control_gateway import RosBridge, Gateway
    rclpy.init(args=["--ros-args",
        "-r","/c50c/set_motion_enabled:=/nx_gateway_check/set_motion_enabled",
        "-r","/c50c/set_manual_control:=/nx_gateway_check/set_manual_control",
        "-r","/c50c/release_navigation:=/nx_gateway_check/release_navigation",
        "-r","/c50c/manual_cmd_vel:=/nx_gateway_check/manual_cmd_vel",
        "-r","/c50c/motion_state:=/nx_gateway_check/motion_state",
        "-r","/c50c/telemetry:=/nx_gateway_check/telemetry",
        "-r","/c50c/bridge_status:=/nx_gateway_check/bridge_status",
        "-p","gated_cmd_topic:=/nx_gateway_check/gated_cmd_vel"])
    bridge=FakeUartBridge();adapter=RosBridge()
    executor=SingleThreadedExecutor();executor.add_node(bridge);executor.add_node(adapter.node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()

    async def check():
        with tempfile.TemporaryDirectory() as directory:
            page=Path(directory)/"index.html";page.write_text("fake-UART test")
            app=Gateway(adapter,"test-only-secret-123",["http://test.local"],page).app()
            async with TestClient(TestServer(app)) as client:
                assert await (await client.get("/")).text()=="fake-UART test"
                await asyncio.sleep(0.3)
                assert not bridge.frames
                ws=await client.ws_connect("/ws",headers={"Origin":"http://test.local"})
                await ws.send_json(dict(type="auth",token="test-only-secret-123"))
                assert (await ws.receive_json())["type"]=="hello"
                await ws.send_json(dict(type="claim"))
                while True:
                    msg=await asyncio.wait_for(ws.receive_json(),3)
                    if msg["type"]=="claimed":break
                    assert msg["type"]!="error",msg
                old_lease = msg["lease"]
                await ws.send_json(dict(type="cmd",seq=1,vx=80,wz=200,lease=msg["lease"]))
                await asyncio.sleep(0.1)
                assert encode_command(.08,.2) in bridge.frames
                # Independent navigation epoch input is ignored while manual owns it.
                navigation=bridge.create_publisher(String,"/nx_gateway_check/gated_cmd_vel",1)
                command=String();command.data=json.dumps(dict(instance=bridge.motion_instance,
                    generation=bridge.motion_generation,vx=-.15,wz=-.4))
                navigation.publish(command);await asyncio.sleep(.06)
                assert bridge.target_vx==.08
                # Brief real ROS/WS interruption stops without losing manual ownership.
                await asyncio.sleep(.4)
                assert bridge.manual_active and bridge.motion_enabled
                assert bridge.target_vx == 0 and bridge.frames[-1] == FRAME_ZERO
                await ws.send_json(dict(type="cmd",seq=2,vx=80,wz=200,lease=old_lease))
                latest = None
                while True:
                    try:
                        payload = await asyncio.wait_for(ws.receive_json(), .025)
                    except asyncio.TimeoutError:
                        break
                    assert payload["type"] != "error", payload
                    if payload["type"] == "telemetry":
                        latest = payload
                assert latest and bridge.manual_active
                await ws.send_json(dict(type="cmd",seq=3,vx=80,wz=200,lease=latest["lease"]))
                await asyncio.sleep(.1)
                assert bridge.target_vx == .08
                await ws.send_json(dict(type="release"))
                while (await ws.receive_json())["type"]!="released":pass
                assert bridge.frames[-1]==FRAME_RELEASE
                marker=len(bridge.frames);await asyncio.sleep(.15)
                assert len(bridge.frames)==marker
                await ws.close()
                print("Gateway integration passed: local HTTP/WS -> ROS -> fake UART, authenticated claim, speed, navigation exclusion, release without zero reclaim.")
    try:
        asyncio.run(check())
    finally:
        executor.shutdown();thread.join(2)
        bridge.shutdown();bridge.destroy_node();adapter.node.destroy_node();rclpy.shutdown()


if __name__=="__main__":
    main()
    gateway_transport()
