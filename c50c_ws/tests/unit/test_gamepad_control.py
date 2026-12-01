import os
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from gamepad_control import A, B, X, Y, LB, RB, EVENT, Pad, ramp


class GamepadTest(unittest.TestCase):
    def setUp(self):
        reader, self.writer = os.pipe2(os.O_NONBLOCK)
        self.addCleanup(os.close, reader)
        self.addCleanup(os.close, self.writer)
        self.pad = Pad(reader)
        self.pad.axes = {0: 0, 1: 0}

    def event(self, key, value, stamp=0, kind=1):
        os.write(self.writer, EVENT.pack(stamp, value, kind, key))
        return self.pad.poll()

    def test_directions_and_claim(self):
        self.assertFalse(self.event(LB, 1, kind=129))
        self.event(LB, 0)
        for key, expected in ((Y, (200, 0)), (A, (-200, 0)),
                              (X, (0, 100)), (B, (0, -100))):
            self.event(key, 1)
            self.assertEqual(self.pad.speed(), expected)
            self.assertFalse(self.event(LB, 1))
            self.event(LB, 0)
            self.event(key, 0)
        self.assertTrue(self.event(LB, 1))
        self.event(LB, 0)
        self.assertFalse(self.pad.held)

    def test_shift_and_hold(self):
        for gear in (1, 2, 0, 1):
            self.event(RB, 1, 10)
            self.event(RB, 0, 100)
            self.assertEqual(self.pad.gear, gear)
        self.event(RB, 1, 10)
        self.pad.rb_local -= 1
        self.pad.poll()
        self.assertEqual(self.pad.gear, 0)
        self.event(RB, 0, 1010)
        self.assertEqual(self.pad.gear, 0)
        self.event(RB, 1, 100)
        self.event(RB, 0, 900)
        self.assertEqual(self.pad.gear, 0)

    def test_stick_and_conflicting_buttons(self):
        self.pad.axes[1] = -32768
        self.assertEqual(self.pad.speed(), (200, 0))
        self.assertFalse(self.event(LB, 1))
        self.event(Y, 1)
        self.event(A, 1)
        self.assertEqual(self.pad.speed(), (0, 0))
        self.assertFalse(self.pad.neutral())
        self.assertEqual(ramp(400, 0, 3), 3)
        self.assertEqual(ramp(0, 300, 3), 0)
