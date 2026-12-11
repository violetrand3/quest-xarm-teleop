#!/usr/bin/env python3
"""X+Y held on the left controller acknowledges, as Enter in the session's terminal does (yam_teleop.ControllerAck).
Runs anywhere."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from teleop_input import InputSample  # noqa: E402
from yam_teleop import ACK_HOLD_S, ControllerAck  # noqa: E402

MS = 1_000_000


def left(now_ns, x, y, age_ms=0):
    return InputSample(now_ns - age_ms * MS, 1, now_ns, ("run", 1, "b", "s", 1, 0, 0), 1, True, (), (0.0, 1.0, -0.3),
                       (0.0, 0.0, 0.0, 1.0), 0.0, 0.0, x, y)


def run(ack, steps, start=0, dt_ms=20):
    """steps: [(x, y, age_ms), ...] one per control step; -> the times (ms) it fired."""
    out = []
    for i, (x, y, age) in enumerate(steps):
        t = start + i * dt_ms * MS
        if ack.update(None if x == "none" else left(t, x, y, age), t):
            out.append(i * dt_ms)
    return out


HOLD = int(ACK_HOLD_S * 1000) // 20  # steps of 20 ms in one hold


class ControllerAckTest(unittest.TestCase):
    def test_a_long_hold_fires_once(self):
        fired = run(ControllerAck(), [(True, True, 0)] * (HOLD * 3))
        self.assertEqual(fired, [HOLD * 20])

    def test_a_short_hold_does_not_fire(self):
        self.assertEqual(run(ControllerAck(), [(True, True, 0)] * (HOLD - 5) + [(False, False, 0)] * 10), [])

    def test_one_button_alone_never_fires(self):
        self.assertEqual(run(ControllerAck(), [(True, False, 0)] * (HOLD * 2) + [(False, True, 0)] * (HOLD * 2)), [])

    def test_release_and_hold_again_fires_again(self):
        steps = [(True, True, 0)] * (HOLD + 2) + [(False, False, 0)] * 3 + [(True, True, 0)] * (HOLD + 2)
        self.assertEqual(len(run(ControllerAck(), steps)), 2)

    def test_stale_or_missing_input_is_not_a_press_nor_a_release(self):
        ack = ControllerAck()
        # stale pictures of the buttons held: no count
        self.assertEqual(run(ack, [(True, True, 400)] * (HOLD * 2)), [])
        self.assertEqual(run(ack, [("none", None, 0)] * (HOLD * 2)), [])
        self.assertEqual(run(ack, [(None, None, 0)] * (HOLD * 2)), [])
        # after firing, a gap in the input with the buttons still held does not let it fire a second time
        ack = ControllerAck()
        steps = [(True, True, 0)] * (HOLD + 2) + [("none", None, 0)] * 5 + [(True, True, 0)] * (HOLD * 2)
        self.assertEqual(len(run(ack, steps)), 1)

    def test_a_gap_restarts_the_count(self):
        steps = [(True, True, 0)] * (HOLD - 5) + [("none", None, 0)] + [(True, True, 0)] * (HOLD - 5)
        self.assertEqual(run(ControllerAck(), steps), [])


if __name__ == "__main__":
    unittest.main()
