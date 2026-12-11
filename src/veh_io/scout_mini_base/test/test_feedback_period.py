"""Verify the status and feedback schedules without opening a CAN transport."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import rclpy
from rclpy.parameter import Parameter

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scout_mini_base.node import ScoutMiniNode


class FeedbackPeriodTest(unittest.TestCase):
    def test_default_and_trial_feedback_keep_status_at_10_hz(self):
        rclpy.init(args=[])
        try:
            with patch("scout_mini_base.node.Driver"):
                for override, expected in (([], [100_000_000]), (
                    [Parameter("feedback_period_sec", value=0.04)], [40_000_000, 100_000_000]
                )):
                    node = ScoutMiniNode(parameter_overrides=override)
                    try:
                        self.assertEqual(sorted(timer.timer_period_ns for timer in node.timers), expected)
                    finally:
                        node.destroy_node()
        finally:
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
