import unittest  # 使用标准库 unittest，避免增加后端测试依赖。
from pathlib import Path  # 用 Path 创建测试地图路径。
from tempfile import NamedTemporaryFile, TemporaryDirectory
from unittest.mock import Mock
from types import SimpleNamespace

from models import FeedbackStatus, NavigationConfig, RelocalizationConfig, SystemState
import ros_adapter
from diagnostics import original_notice
from ros_adapter import ROS2Adapter  # 测试 Web 后端 ROS 适配层的生命周期保护。


class FakeNode:  # 模拟 rclpy node 的 ROS graph 查询能力。
    def __init__(self, names_and_namespaces):
        self._names_and_namespaces = names_and_namespaces

    def get_node_names_and_namespaces(self):
        return list(self._names_and_namespaces)


class FakeManager:  # 模拟 launch 进程管理器。
    def __init__(self, running=False):
        self.running = running
        self.stop_count = 0

    def current_state(self):
        return object() if self.running else None

    def stop(self):
        self.stop_count += 1
        self.running = False
        return object()


class FakeGoalHandle:  # 模拟正在执行的导航 goal。
    def __init__(self):
        self.cancel_count = 0

    def cancel_goal_async(self):
        self.cancel_count += 1


class FakeExecutor:  # 模拟 ROS executor shutdown。
    def __init__(self):
        self.shutdown_count = 0

    def shutdown(self):
        self.shutdown_count += 1


class FakeThread:  # 模拟 spin 线程。
    def __init__(self):
        self.join_count = 0

    def join(self, timeout=None):
        self.join_count += 1


class ROS2AdapterLifecycleTest(unittest.TestCase):
    def _adapter_with_graph(self, names_and_namespaces):
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.node = FakeNode(names_and_namespaces)
        adapter.mapping_manager = FakeManager()
        adapter.navigation_manager = FakeManager()
        adapter.relocalization_manager = FakeManager()
        adapter.state = SystemState.IDLE
        adapter.feedback_history = []
        return adapter

    def _mapping(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        adapter = self._adapter_with_graph([])
        adapter.state = SystemState.MAPPING
        adapter.operation_context = {"session_id": "session1", "operation": "mapping"}
        state = SimpleNamespace(saved=False, global_map_name="test.pcd", pid=52, log_path="test",
                                config=SimpleNamespace(map_name="demo", save_patches=True,
                                                       save_dir=str(Path(tmp.name) / "demo")))
        adapter.mapping_manager = Mock()
        adapter.mapping_manager.current_state.return_value = state
        adapter.mapping_manager.stop.return_value = SimpleNamespace(was_running=True, pid=52)
        adapter.save_maps_client = object()
        adapter._call_service = Mock()
        return adapter, state

    @staticmethod
    def _export(client, request, service, **kwargs):
        folder = Path(request.file_path)
        (folder / "patches").mkdir()
        data = b"FIELDS x y z\nSIZE 4 4 4\nCOUNT 1 1 1\nPOINTS 1\nDATA binary\n" + bytes(12)
        (folder / "test.pcd").write_bytes(data)
        (folder / "patches" / "0.pcd").write_bytes(data)
        (folder / "poses.txt").write_text("0.pcd 0 0 0 1 0 0 0\n")
        return SimpleNamespace(success=True, message="saved")

    def test_mapping_rejects_wrong_target_duplicate_start_and_absent_launch(self):
        a, state = self._mapping()
        for session, name in [("", "demo"), ("session2", "demo"), ("session1", "other")]:
            self.assertFalse(a.stop_mapping("1", session, name).feedback)
        self.assertFalse(a.start_mapping("2").feedback)
        self.assertEqual(a.state, SystemState.MAPPING)
        a.mapping_manager.current_state.return_value = None
        self.assertFalse(a.stop_mapping("3", "session1", "demo").feedback)
        a._call_service.assert_not_called()
        a.mapping_manager.stop.assert_not_called()

    def test_mapping_save_retry_isolated_and_stop_retry_does_not_overwrite(self):
        a, state = self._mapping()
        output = Path(state.config.save_dir)
        def partial(*args, **kwargs):
            result = self._export(*args, **kwargs)
            (Path(args[1].file_path) / "test.pcd").write_bytes(b"")
            return result
        for failure in [TimeoutError("late"), partial, lambda *args, **kw: SimpleNamespace(success=False, message="no keyframes")]:
            a._call_service.side_effect = failure
            result = a.stop_mapping("1", "session1", "demo")
            self.assertFalse(result.feedback)
            self.assertFalse(result.details["save_success"])
            self.assertTrue(result.details["mapping_running"])
            self.assertEqual(result.state, SystemState.MAPPING)
            self.assertFalse(output.exists())
            a.mapping_manager.stop.assert_not_called()
        a._call_service.side_effect = self._export
        a.mapping_manager.stop.side_effect = TimeoutError("slow shutdown")
        result = a.stop_mapping("2", "session1", "demo")
        self.assertFalse(result.feedback)
        self.assertTrue(result.details["save_success"])
        self.assertTrue(result.details["mapping_running"])
        self.assertTrue((output / "test.pcd").exists())
        self.assertEqual(len({call.args[1].file_path for call in a._call_service.call_args_list}), 4)
        a.mapping_manager.stop.side_effect = None
        result = a.stop_mapping("3", "session1", "demo")
        self.assertEqual(a._call_service.call_count, 4)
        self.assertTrue(result.feedback)
        self.assertFalse(result.details["mapping_running"])
        self.assertEqual(result.state, SystemState.IDLE)

    def test_mapping_never_replaces_existing_map(self):
        a, state = self._mapping()
        output = Path(state.config.save_dir)
        output.mkdir()
        (output / "test.pcd").write_bytes(b"previous map")
        a._call_service.side_effect = self._export
        self.assertFalse(a.stop_mapping("1", "session1", "demo").feedback)
        self.assertEqual((output / "test.pcd").read_bytes(), b"previous map")
        a.mapping_manager.stop.assert_not_called()

    def test_service_clients_do_not_share_action_callback_group(self):
        import ast
        tree = ast.parse(Path(ros_adapter.__file__).read_text())
        clients = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                   and isinstance(n.func, ast.Attribute) and n.func.attr == 'create_client'
                   and n.args and isinstance(n.args[0], ast.Name)
                   and n.args[0].id in {'SetTopologyFile', 'Relocalize', 'IsValid', 'PreloadMap', 'SaveMaps'}]
        self.assertEqual(len(clients), 5)
        for client in clients:
            group = next(k.value for k in client.keywords if k.arg == 'callback_group')
            self.assertEqual(group.attr, '_service_callback_group')

    def test_stop_reports_lingering_owned_nodes_without_claiming_success(self):
        adapter = self._adapter_with_graph([])
        adapter._release_navigation_epoch = lambda epoch: None
        adapter._capture_navigation_epoch = lambda: None
        adapter._archive_safety = lambda: None
        adapter._publish_zero_cmd = lambda: None
        adapter.current_goal_handle = None
        result = SimpleNamespace(was_running=True, pid=1, log_path='test')
        for manager in [adapter.mapping_manager, adapter.navigation_manager, adapter.relocalization_manager]:
            manager.stop = lambda: result
        adapter._wait_for_ros_nodes_absent = lambda names: ['/localizer/localizer_node']
        statuses = []
        adapter._set_navigation_status = lambda **kw: statuses.append(kw)
        feedback = adapter.stop_all('seq')
        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertIn('cleanup incomplete', original_notice(feedback))
        self.assertEqual(statuses[-1]['state'], 'cleanup_pending')
        # Managers no longer own launch parents, but repeated stop must still
        # verify the previously recorded nodes rather than report false success.
        stopped = SimpleNamespace(was_running=False, pid=None, log_path=None)
        for manager in [adapter.mapping_manager, adapter.navigation_manager, adapter.relocalization_manager]:
            manager.stop = lambda: stopped
        checked = []
        adapter._wait_for_ros_nodes_absent = lambda names: checked.append(list(names)) or list(names)
        again = adapter.stop_all('seq2')
        self.assertEqual(again.feedback, FeedbackStatus.FAILURE)
        self.assertIn('/localizer/localizer_node', checked[-1])
        adapter._wait_for_ros_nodes_absent = lambda names: []
        adapter._clear_active_task_sequence = lambda: None
        adapter._end_navigation_visual_session = lambda: None
        final = adapter.stop_all('seq3')
        self.assertEqual(final.feedback, FeedbackStatus.SUCCESS)
        self.assertEqual(adapter.pending_cleanup_nodes, [])

    def test_start_relocalization_rejects_existing_external_localizer_node(self):
        adapter = self._adapter_with_graph([("localizer_node", "/localizer")])

        feedback = adapter.start_relocalization("seq", RelocalizationConfig())

        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertIn("/localizer/localizer_node", original_notice(feedback))

    def test_start_navigation_rejects_existing_external_topo_nav_node(self):
        adapter = self._adapter_with_graph([("topo_nav_node", "/")])

        feedback = adapter.start_navigation("seq", NavigationConfig(map_path=str(Path("/tmp/map.pcd"))))

        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertIn("/topo_nav_node", original_notice(feedback))

    def test_shutdown_stops_owned_launches_once_and_cancels_goal(self):
        adapter = self._adapter_with_graph([])
        adapter.mapping_manager = FakeManager(running=True)
        adapter.navigation_manager = FakeManager(running=True)
        adapter.relocalization_manager = FakeManager(running=True)
        goal_handle = FakeGoalHandle()
        adapter.current_goal_handle = goal_handle
        adapter.current_goal_node_name = "n1"
        adapter.paused_goal_node_name = "n2"
        adapter.executor = FakeExecutor()
        adapter.spin_thread = FakeThread()
        adapter.node = None
        adapter._shutdown_started = False
        zero_cmd_calls = []
        adapter._publish_zero_cmd = lambda: zero_cmd_calls.append(True)

        adapter.shutdown()
        adapter.shutdown()

        self.assertEqual(adapter.mapping_manager.stop_count, 1)
        self.assertEqual(adapter.navigation_manager.stop_count, 1)
        self.assertEqual(adapter.relocalization_manager.stop_count, 1)
        self.assertEqual(goal_handle.cancel_count, 1)
        self.assertEqual(zero_cmd_calls, [True])
        self.assertEqual(adapter.executor.shutdown_count, 1)
        self.assertEqual(adapter.spin_thread.join_count, 1)

    def test_relocalization_init_distinguishes_omitted_and_explicit_zero_height(self):
        class FakeRelocalize:
            class Request:
                pass

        adapter = self._adapter_with_graph([])
        map_file = NamedTemporaryFile(suffix=".pcd")
        adapter.selected_map_path = Path(map_file.name)
        adapter.last_map_path = None
        adapter.last_map_dir = None
        adapter.last_map_name = None
        adapter.relocalize_client = object()
        requests = []
        adapter._call_service = lambda client, request, service, timeout_sec: (
            requests.append(request) or SimpleNamespace(success=True, message="accepted")
        )

        original_relocalize = ros_adapter.Relocalize
        ros_adapter.Relocalize = FakeRelocalize
        try:
            adapter.init_relocalization(
                "no-z", RelocalizationConfig(x=1.0, y=2.0, yaw=0.3))
            adapter.init_relocalization(
                "zero-z", RelocalizationConfig(x=1.0, y=2.0, z=0.0, yaw=0.3))
        finally:
            ros_adapter.Relocalize = original_relocalize
            map_file.close()

        self.assertFalse(requests[0].use_z)
        self.assertEqual(requests[0].z, 0.0)
        self.assertTrue(requests[1].use_z)
        self.assertEqual(requests[1].z, 0.0)

    def test_relocalization_init_reports_service_rejection(self):
        class FakeRelocalize:
            class Request:
                pass

        adapter = self._adapter_with_graph([])
        map_file = NamedTemporaryFile(suffix=".pcd")
        adapter.selected_map_path = Path(map_file.name)
        adapter.last_map_path = None
        adapter.last_map_dir = None
        adapter.last_map_name = None
        adapter.relocalize_client = object()
        adapter._call_service = lambda client, request, service, timeout_sec: (
            SimpleNamespace(
                success=False,
                message="LIO_NOT_READY: waiting for consecutive valid synchronized cloud/odom inputs: current=4 required=10",
            )
        )

        original_relocalize = ros_adapter.Relocalize
        ros_adapter.Relocalize = FakeRelocalize
        try:
            feedback = adapter.init_relocalization(
                "not-ready", RelocalizationConfig(x=1.0, y=2.0, yaw=0.3))
        finally:
            ros_adapter.Relocalize = original_relocalize
            map_file.close()

        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertIn("Relocalization request rejected", original_notice(feedback))
        self.assertIn("current=4 required=10", original_notice(feedback))
        self.assertNotIn("Relocalization request sent", original_notice(feedback))

    def test_bridge_motion_control_updates_adapter_state(self):
        adapter = self._adapter_with_graph([])
        adapter.bridge_motion_enable_client = object()
        adapter.bridge_motion_enabled = None
        requests = []
        adapter._call_service = lambda client, request, service, timeout_sec: (
            requests.append(request) or SimpleNamespace(success=True, message="ok")
        )

        stop_feedback = adapter.set_bridge_motion_enabled("stop-seq", False)
        self.assertFalse(adapter.bridge_motion_enabled)
        run_feedback = adapter.set_bridge_motion_enabled("run-seq", True)

        self.assertEqual(stop_feedback.feedback, FeedbackStatus.SUCCESS)
        self.assertEqual(run_feedback.feedback, FeedbackStatus.SUCCESS)
        self.assertFalse(requests[0].data)
        self.assertTrue(requests[1].data)
        self.assertTrue(adapter.bridge_motion_enabled)


    def _c50c_gate_adapter(self):
        from motion_gate_state import MotionGateState
        adapter = self._adapter_with_graph([])
        adapter.motion_backend = "c50c"
        adapter.bridge_motion_service_name = "/c50c/set_motion_enabled"
        adapter.bridge_motion_enable_client = object()
        adapter.motion_gate_state = MotionGateState()
        adapter.bridge_motion_enabled = None
        return adapter

    def test_c50c_gate_requires_matching_state_readback(self):
        import json
        adapter = self._c50c_gate_adapter()
        state = {"instance": "a"*32, "generation": 0, "enabled": False, "ready": True}
        adapter.motion_gate_state.update(json.dumps(state))
        calls = []
        def service(client, request, service_name, timeout_sec):
            calls.append((service_name, request.data))
            state["generation"] += 1
            state["enabled"] = request.data
            adapter.motion_gate_state.update(json.dumps(state))
            return SimpleNamespace(success=True, message=json.dumps(state))
        adapter._call_service = service
        self.assertEqual(adapter.set_bridge_motion_enabled("run", True).feedback, FeedbackStatus.SUCCESS)
        self.assertTrue(adapter._observed_bridge_motion_enabled())
        self.assertEqual(adapter.set_bridge_motion_enabled("stop", False).feedback, FeedbackStatus.SUCCESS)
        self.assertFalse(adapter._observed_bridge_motion_enabled())
        self.assertEqual(calls, [("/c50c/set_motion_enabled", True), ("/c50c/set_motion_enabled", False)])

    def test_unknown_c50c_state_refuses_enable_and_requests_inhibit(self):
        adapter = self._c50c_gate_adapter()
        calls = []
        adapter._call_service = lambda client, request, service, timeout_sec: (
            calls.append(request.data) or SimpleNamespace(success=True, message="{}"))
        feedback = adapter.set_bridge_motion_enabled("run", True)
        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertEqual(calls, [False])
        self.assertIsNone(adapter._observed_bridge_motion_enabled())

    def test_c50c_enable_reply_timeout_requests_inhibit(self):
        import json
        adapter = self._c50c_gate_adapter()
        adapter.motion_gate_state.update(json.dumps(
            {"instance":"a"*32,"generation":0,"enabled":False,"ready":True}))
        calls = []
        def service(client, request, service_name, timeout_sec):
            calls.append(request.data)
            if request.data:
                raise TimeoutError("lost acknowledgement")
            return SimpleNamespace(success=True, message="{}")
        adapter._call_service = service
        self.assertEqual(adapter.set_bridge_motion_enabled("run", True).feedback, FeedbackStatus.FAILURE)
        self.assertEqual(calls, [True, False])

    def test_c50c_stop_is_allowed_even_when_state_unknown(self):
        import json
        adapter = self._c50c_gate_adapter()
        def service(client, request, service_name, timeout_sec):
            self.assertFalse(request.data)
            state={"instance":"a"*32,"generation":1,"enabled":False,"ready":True}
            adapter.motion_gate_state.update(json.dumps(state))
            return SimpleNamespace(success=True,message=json.dumps(state))
        adapter._call_service=service
        self.assertEqual(adapter.set_bridge_motion_enabled("stop",False).feedback,FeedbackStatus.SUCCESS)

    def test_c50c_unobserved_enable_ack_is_failure_and_inhibits_again(self):
        import json
        adapter=self._c50c_gate_adapter()
        state={"instance":"a"*32,"generation":0,"enabled":False,"ready":True}
        adapter.motion_gate_state.update(json.dumps(state))
        calls=[]
        def service(client,request,service_name,timeout_sec):
            calls.append(request.data)
            ack=dict(state,generation=len(calls),enabled=request.data)
            return SimpleNamespace(success=True,message=json.dumps(ack))
        adapter._call_service=service
        self.assertEqual(adapter.set_bridge_motion_enabled("run",True).feedback,FeedbackStatus.FAILURE)
        self.assertEqual(calls,[True,False])


    def test_feedback_is_chinese_with_raw_evidence_and_trace(self):
        adapter=self._adapter_with_graph([])
        feedback=adapter._create_feedback("request-1",False,
            "Relocalization request rejected: current=4 required=10")
        self.assertIn("重定位请求被拒绝",feedback.notice)
        detail=feedback.details["diagnostic"]
        self.assertEqual(detail["code"],"RELOCALIZATION_REJECTED")
        self.assertTrue(detail["trace_id"].startswith("NX-"))
        self.assertIn("current=4 required=10",detail["original_notice"])

    def test_archive_safety_does_not_leave_old_live_fault(self):
        import time
        adapter=self._adapter_with_graph([])
        adapter.safety_accepting=True
        adapter.safety_received_at=time.monotonic()
        adapter.navigation_safety={"state":"FAULT_LOCKED","reason":"old"}
        adapter.latest_safety_event={"event_id":2}
        self.assertIsNotNone(adapter._current_safety())
        adapter._archive_safety()
        self.assertIsNone(adapter._current_safety())
        self.assertFalse(adapter.safety_accepting)
        self.assertEqual(adapter.last_safety_record["status"]["reason"],"old")
        self.assertFalse(adapter.last_safety_record["is_live"])
        adapter._safety_status_callback(object())
        self.assertIsNone(adapter.navigation_safety)

    def test_stale_safety_is_not_current(self):
        import time
        adapter=self._adapter_with_graph([])
        adapter.safety_accepting=True
        adapter.safety_received_at=time.monotonic()-3
        adapter.navigation_safety={"state":"NORMAL"}
        self.assertIsNone(adapter._current_safety())

    def test_diff_car_refuses_unitree_execution_backend(self):
        adapter=self._adapter_with_graph([])
        adapter.motion_backend="unitree"
        feedback=adapter.start_navigation("seq",NavigationConfig())
        self.assertEqual(feedback.feedback,FeedbackStatus.FAILURE)
        self.assertIn("必须使用 C50C",feedback.notice)

    def test_safety_timeout_translation_does_not_claim_actual_jump(self):
        from diagnostics import explain_safety
        result=explain_safety("SAFETY_LOCALIZATION_DISCONTINUITY",
            "SAFETY_STOPPED_TF_FAULT | STOPPED_TF_OBSERVATION_TIMEOUT")
        self.assertEqual(result["title"],"停车观察超时")
        self.assertIn("不等同于实际位姿跳变",result["hint"])


    def test_diagnostic_log_is_persistent_and_retains_trace(self):
        import json
        import tempfile
        from diagnostics import diagnostic_logger
        with tempfile.TemporaryDirectory() as directory:
            adapter=self._adapter_with_graph([])
            adapter.diagnostic_logger=diagnostic_logger(directory)
            feedback=adapter._create_feedback("seq",False,"raw unexpected cause")
            lines=(Path(directory)/"diagnostics.jsonl").read_text().splitlines()
            record=json.loads(lines[-1])
            self.assertEqual(record["trace_id"],feedback.details["diagnostic"]["trace_id"])
            self.assertEqual(record["original_notice"],"raw unexpected cause")

    def test_operation_context_names_actual_requested_profile_files(self):
        adapter=self._adapter_with_graph([])
        adapter.last_map_name="test1"
        adapter._set_operation_context("navigation","diff_car","/tmp/nav.log",
                                      topo="topo_nav_diff_car.yaml")
        self.assertEqual(adapter.operation_context["profile_label"],"Diff_Car")
        self.assertEqual(adapter.operation_context["profile_source"],"launch_request")
        self.assertEqual(adapter.operation_context["config_files"]["topo"],"topo_nav_diff_car.yaml")
        self.assertTrue(adapter.safety_accepting)


if __name__ == "__main__":  # 允许直接运行本测试文件。
    unittest.main()
