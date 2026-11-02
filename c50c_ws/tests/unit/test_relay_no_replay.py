"""Exercise production relay callbacks with an in-memory ROS stub."""
import ast
import math
import json
import re
from pathlib import Path
from types import SimpleNamespace
import unittest

SOURCE=Path(__file__).resolve().parents[2] / "scripts/c50c_cmd_vel_relay.py"


class Twist:
    def __init__(self):
        self.linear=SimpleNamespace(x=0.0,y=0.0,z=0.0)
        self.angular=SimpleNamespace(x=0.0,y=0.0,z=0.0)


def run_callbacks(plan):
    now=[10.0];sent=[]
    class Node:
        def __init__(self,name): pass
        def create_publisher(self,kind,name,depth):
            if name == "/c50c/cmd_vel":
                return SimpleNamespace(publish=lambda m: sent.append((m.linear.x,m.angular.z)))
            return SimpleNamespace(publish=lambda m: None)
        def create_subscription(self,kind,name,callback,depth):
            if name == "/cmd_vel": self.callback=callback
            else: self.gate_callback=callback
        def create_timer(self,period,callback): self.timer=callback
        def get_logger(self): return SimpleNamespace(info=lambda *args:None)
        def destroy_node(self): pass
    tree=ast.parse(SOURCE.read_text())
    nodes=[n for n in tree.body if isinstance(n,(ast.Assign,ast.FunctionDef))]
    def spin(node):
        node.gate_callback(SimpleNamespace(data=json.dumps(
            {"instance":"a"*32,"generation":1,"enabled":True,"ready":True})))
        # Consume the startup transition barrier, then exercise steady traffic.
        node.callback(Twist())
        sent.clear()
        plan(node,now,sent)
    ns=dict(math=math,json=json,re=re,String=type("String",(),{}),time=SimpleNamespace(monotonic=lambda:now[0],sleep=lambda t:None),
            Node=Node,Twist=Twist,
            rclpy=SimpleNamespace(init=lambda:None,shutdown=lambda:None,
                spin=spin,
                executors=SimpleNamespace(ExternalShutdownException=RuntimeError)))
    exec(compile(ast.Module(body=nodes,type_ignores=[]),str(SOURCE),"exec"),ns)
    ns["main"]()
    return sent


def send(node,vx):
    msg=Twist();msg.linear.x=vx;node.callback(msg)


class RelayNoReplay(unittest.TestCase):
    def test_fresh_timers_never_repeat_cached_nonzero(self):
        def plan(node,now,sent):
            send(node,0.1)
            for t in [10.05,10.10,10.15,10.20]:
                now[0]=t;node.timer()
            self.assertEqual(sent,[(0.1,0.0)])
        run_callbacks(plan)

    def test_stale_timer_sends_zero_without_new_input(self):
        def plan(node,now,sent):
            send(node,0.1);now[0]=10.26;node.timer()
            self.assertEqual(sent,[(0.1,0.0),(0.0,0.0)])
        run_callbacks(plan)

    def test_new_upstream_message_required_for_next_nonzero(self):
        def plan(node,now,sent):
            send(node,0.1);now[0]=10.26;node.timer()
            now[0]=10.35;node.timer()
            self.assertEqual(sum(vx!=0 for vx,wz in sent),1)
            send(node,0.05)
            self.assertEqual(sent[-1],(0.05,0.0))
            self.assertEqual(sum(vx!=0 for vx,wz in sent),2)
        run_callbacks(plan)


    def test_disabled_gate_discards_new_upstream_nonzero(self):
        def plan(node,now,sent):
            node.gate_callback(SimpleNamespace(data=json.dumps(
                {"instance":"a"*32,"generation":2,"enabled":False,"ready":True})))
            send(node,0.1)
            self.assertTrue(all(vx==0 and wz==0 for vx,wz in sent))
        run_callbacks(plan)


    def test_pending_pre_enable_callback_is_discarded_before_new_command(self):
        def plan(node,now,sent):
            node.gate_callback(SimpleNamespace(data=json.dumps(
                {"instance":"a"*32,"generation":2,"enabled":False,"ready":True})))
            node.gate_callback(SimpleNamespace(data=json.dumps(
                {"instance":"a"*32,"generation":3,"enabled":True,"ready":True})))
            # Model an old depth-one Twist dispatched after the gate callback.
            send(node,0.1)
            self.assertTrue(all(vx==0 and wz==0 for vx,wz in sent))
            send(node,0.05)
            self.assertEqual(sent[-1],(0.05,0.0))
        run_callbacks(plan)


if __name__=="__main__":unittest.main()
