import json
import unittest
from motion_gate_state import MotionGateState


class MotionStateTest(unittest.TestCase):
    def setUp(self):
        self.now=10.0
        self.tracker=MotionGateState(clock=lambda:self.now)
        self.state={"instance":"a"*32,"generation":1,"enabled":False,"ready":True}
    def test_unknown_then_valid_observation(self):
        self.assertIsNone(self.tracker.observed())
        self.assertTrue(self.tracker.update(json.dumps(self.state)))
        self.assertFalse(self.tracker.observed()["enabled"])
    def test_stale_and_clock_rollback_are_unknown(self):
        self.tracker.update(json.dumps(self.state))
        self.now=12.6;self.assertIsNone(self.tracker.observed())
        self.now=9;self.assertIsNone(self.tracker.observed())
    def test_ack_requires_matching_process_generation_and_receipt(self):
        self.tracker.update(json.dumps(self.state))
        self.assertTrue(self.tracker.confirms(self.state,10))
        self.assertFalse(self.tracker.confirms(self.state,10.01))
        for k,v in [("instance","b"*32),("generation",2),("enabled",True)]:
            ack=dict(self.state);ack[k]=v
            self.assertFalse(self.tracker.confirms(ack,10))
    def test_malformed_payload_does_not_refresh_state(self):
        self.tracker.update(json.dumps(self.state));self.now=11
        for data in ["nonsense","[]",json.dumps(dict(self.state,enabled=1)),
                     json.dumps(dict(self.state,generation=True)),
                     json.dumps(dict(self.state,instance="bad")),
                     json.dumps(dict(self.state,ready=1)),
                     json.dumps({k:v for k,v in self.state.items() if k!="ready"}),
                     json.dumps(dict(self.state,extra=0))]:
            self.assertFalse(self.tracker.update(data))
        self.now=12.6;self.assertIsNone(self.tracker.observed())
    def test_restart_inhibited_state_replaces_old_enabled_state(self):
        self.tracker.update(json.dumps(dict(self.state,enabled=True)))
        self.now=11
        self.tracker.update(json.dumps(dict(self.state,instance="b"*32,generation=0)))
        self.assertFalse(self.tracker.observed()["enabled"])


if __name__=="__main__":unittest.main()
