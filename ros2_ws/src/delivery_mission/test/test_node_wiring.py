"""Static wiring checks of the ROS nodes (no ROS needed: AST only)."""
import ast
import os
import sys
import unittest
from dataclasses import is_dataclass

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from delivery_mission.core import mission as M  # noqa: E402


def methods(path, cls):
    tree = ast.parse(open(path, encoding="utf-8").read())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls)
    return {f.name for f in node.body if isinstance(f, ast.FunctionDef)}


class WiringTests(unittest.TestCase):
    def test_every_mission_command_has_a_handler(self):
        commands = {name for name, obj in vars(M).items() if is_dataclass(obj) and obj.__module__ == M.__name__
                    and name not in ("MissionConfig", "_Counters")}
        handlers = {m[4:] for m in methods(os.path.join(HERE, "..", "delivery_mission", "mission_node.py"),
                                           "MissionNode") if m.startswith("_do_")}
        self.assertEqual(commands - handlers, set(), "commands without a _do_ handler in mission_node")
        self.assertEqual(handlers - commands, set(), "handlers for unknown commands")


if __name__ == "__main__":
    unittest.main()
