"""yam_live.py runs at exactly the speed level and hand scale the operator confirmed (2026-12-07: a NERO session
confirmed at 15 cm/s ran at 7.5, because the session script took the YAM's speed from the settings). Nothing is
opened: the program refuses before the arms or the cell are touched."""

from __future__ import annotations

import contextlib
import io
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import yam_live  # noqa: E402

SAID = "Operator x at the terminal prompt of scripts/teleop nero-record: both real NERO arms, speed level {s} cm/s, hand scale {k}, until Ctrl-C."


def run(args: list[str]) -> tuple[int, str]:
    err = io.StringIO()
    with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
        rc = yam_live.main(args)
    return rc, err.getvalue()


class ConfirmedValuesOnly(unittest.TestCase):
    def test_a_speed_other_than_the_confirmed_one_is_refused(self):
        rc, err = run(["--arms", "sim", "--robot", "nero", "--cell", "/nonexistent", "--speed", "7.5",
                       "--human-confirmation", SAID.format(s=15, k=0.667)])
        self.assertEqual(rc, 2)
        self.assertIn("confirmed speed level 15", err)

    def test_a_scale_other_than_the_confirmed_one_is_refused(self):
        rc, err = run(["--arms", "sim", "--speed", "15", "--scale", "1.0", "--human-confirmation", SAID.format(s=15, k=0.667)])
        self.assertEqual(rc, 2)
        self.assertIn("confirmed hand scale 0.667", err)


if __name__ == "__main__":
    unittest.main()
