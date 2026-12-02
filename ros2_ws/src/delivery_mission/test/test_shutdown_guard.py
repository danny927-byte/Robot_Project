"""Every ROS node's main() ends quietly when launch shuts the context down first (no ROS needed).

Without the guard, Ctrl-C / launch shutdown left an RCLError "context is not valid" traceback and
exit code 1 from the nodes (docs/08 2026-12-03: 9 tracebacks in 5 runs, all after done).
"""
import re
import unittest
from pathlib import Path

SRC = Path(__file__).resolve().parents[2]
GUARD = re.compile(r"except Exception(?: as \w+)?:[^\n]*\n\s+if rclpy\.ok\(\):\n\s+raise")


class ShutdownGuardTests(unittest.TestCase):
    def test_every_spinning_node_has_the_guard(self):
        nodes = [p for p in SRC.rglob("*.py") if "rclpy.spin(" in p.read_text(encoding="utf-8")
                 and "/test/" not in p.as_posix()]
        self.assertGreaterEqual(len(nodes), 10)
        missing = [str(p.relative_to(SRC)) for p in nodes if not GUARD.search(p.read_text(encoding="utf-8"))]
        self.assertEqual(missing, [])


if __name__ == "__main__":
    unittest.main()
