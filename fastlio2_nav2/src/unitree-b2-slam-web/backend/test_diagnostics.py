"""Operator feedback regressions from actual mapping/navigation operations."""
import unittest
from diagnostics import explain_notice


class NoticeTests(unittest.TestCase):
    def test_real_success_messages_do_not_become_failures(self):
        cases = [
            ("Waypoint 'p1' recorded at map (1.43, -0.03, yaw=-0.00)", "WAYPOINT_RECORDED"),
            ("Topology navigation goal accepted", "NAV_GOAL_ACCEPTED"),
            ("Topology navigation feedback updated.", "NAV_PROGRESS"),
            ("Topology navigation finished: topology navigation finished", "NAV_SUCCEEDED"),
            ("Topology waypoint finished: done. Continue to 'p1'.", "NAV_WAYPOINT_REACHED"),
        ]
        for raw, expected in cases:
            with self.subTest(raw=raw):
                self.assertEqual(explain_notice(True, raw)["code"], expected)

    def test_failed_messages_do_not_use_success_codes(self):
        for raw in ("Waypoint 'p1' already exists", "Topology navigation finished unexpectedly"):
            self.assertNotIn(explain_notice(False, raw)["code"],
                             {"WAYPOINT_RECORDED", "NAV_SUCCEEDED"})
        self.assertEqual(explain_notice(False, "Waypoint 'p1' already exists")["code"],
                         "WAYPOINT_REJECTED")

    def test_safety_and_hardware_failures_retain_specific_diagnostics(self):
        cases = [
            ("Waypoint localization verification failed: stale", "WAYPOINT_SAFETY_REJECTED"),
            ("Failed to confirm motion output: C50C hardware is not ready", "MOTION_GATE_UNCONFIRMED"),
            ("Topology navigation failed: SAFETY_OBSTACLE_BLOCKED", "SAFETY_OBSTACLE_BLOCKED"),
            ("Failed to start mapping launch: missing file", "PROCESS_START_FAILED"),
        ]
        for raw, expected in cases:
            with self.subTest(raw=raw):
                result = explain_notice(False, raw)
                self.assertEqual(result["code"], expected)
                self.assertTrue(result["hint"])

    def test_structured_success_avoids_generic_failure_prefix(self):
        self.assertEqual(explain_notice(True, "Existing topology reused")["code"], "OPERATION_OK")
        self.assertEqual(explain_notice(False, "Existing ROS node")["code"], "ROS_NODE_CONFLICT")


if __name__ == "__main__":
    unittest.main()
