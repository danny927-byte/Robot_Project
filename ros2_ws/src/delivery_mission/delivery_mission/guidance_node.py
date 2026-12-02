"""Medication guidance node: prepares the handover text while the robot drives to the waiting room.

On ``/delivery/status`` state ``start_on_state`` (default ``to_waiting_room``, i.e. after the bag QR
matched the prescription) it looks up the delivery's prescription in the delivery DB, loads the
pharmacist-confirmed record and mock documents from ``records_dir`` and, in a worker thread, asks the
LLM (``llm:=true``) or uses the template (core/guidance.py). The result is published latched on
``/delivery/guidance`` (std_msgs/String, JSON) and saved to ``<data_dir>/runtime/guidance/<delivery_id>.json``.
The mission never waits on it; on ``handover`` the latest guidance for that delivery is logged
(``guidance shown ...``) and re-published.
"""
import json
import sqlite3
import threading
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from delivery_interfaces.msg import DeliveryStatus
from delivery_mission.core.guidance import (GeminiBackend, Guidance, RecordError, documents_exist, load_record,
                                            make_guidance, template_text)


class GuidanceNode(Node):
    def __init__(self):
        super().__init__("guidance")
        p = self.declare_parameter
        p("records_dir", "data/examples/records")
        p("db_path", "data/runtime/deliveries.db")
        p("out_dir", "data/runtime/guidance")
        p("llm", False)
        p("model", "gemini-3-flash-preview")
        p("timeout_s", 30.0)  # free-tier replies took 13-15 s (2026-12-02); the trip to the waiting room is >66 s
        p("start_on_state", "to_waiting_room")
        self.records = Path(self.get_parameter("records_dir").value)
        self.out_dir = Path(self.get_parameter("out_dir").value)
        self.backend = None
        if self.get_parameter("llm").value:
            backend = GeminiBackend(self.get_parameter("model").value)
            if backend.available:
                self.backend = backend
            else:
                self.get_logger().warn("guidance: llm:=true but no API key (GEMINI_API_KEY or "
                                       "~/.config/robot_project/gemini_api_key); using the template")
        self.started, self.results = set(), {}
        self.lock = threading.Lock()
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, "/delivery/guidance", latched)
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, latched)
        self.get_logger().info(f"guidance: {'llm ' + self.backend.name if self.backend else 'template only'}, "
                               f"records {self.records}")

    def _prescription_id(self, delivery_id):
        db = sqlite3.connect(f"file:{self.get_parameter('db_path').value}?mode=ro", uri=True, timeout=2.0)
        try:
            row = db.execute("SELECT prescription_id FROM deliveries WHERE delivery_id=?", (delivery_id,)).fetchone()
        finally:
            db.close()
        return row[0] if row else None

    def _on_status(self, msg):
        did = msg.delivery_id
        if msg.state == self.get_parameter("start_on_state").value and did and did not in self.started:
            self.started.add(did)
            threading.Thread(target=self._prepare, args=(did,), daemon=True).start()
        elif msg.state == "handover":
            with self.lock:
                payload = self.results.get(did)
            if payload is None:
                self.get_logger().warn(f"guidance shown {did}: not ready")
                return
            self.get_logger().info(f"guidance shown {did}: source={payload['source']} text={payload['text']}")
            self.pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _prepare(self, did):
        try:
            rx = self._prescription_id(did)
            if rx is None:
                raise RecordError(f"delivery {did} not in DB")
            rec = load_record(self.records, rx)
        except (RecordError, sqlite3.Error) as exc:
            self.get_logger().error(f"guidance {did}: no record ({exc})")
            return
        missing = documents_exist(rec)
        backend = self.backend
        if missing and backend is not None:
            self.get_logger().warn(f"guidance {did}: documents missing {[m.name for m in missing]}; template")
            backend = None
        g = make_guidance(rec, backend, self.get_parameter("timeout_s").value) if backend else \
            Guidance(template_text(rec), "template", "llm_disabled" if self.backend is None else "documents_missing")
        payload = json.loads(g.to_json(did, rx))
        with self.lock:
            self.results[did] = payload
        try:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            (self.out_dir / f"{did}.json").write_text(json.dumps(payload, ensure_ascii=False, indent=1),
                                                      encoding="utf-8")
        except OSError as exc:
            self.get_logger().warn(f"guidance {did}: not saved ({exc})")
        if not rclpy.ok():  # launch shut down while the LLM was answering: the file above is enough
            return
        self.get_logger().info(f"guidance ready {did}: source={g.source} reason={g.reason or '-'} "
                               f"latency={g.latency_s:.2f}s model={g.model or '-'}")
        self.pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main():
    rclpy.init()
    node = GuidanceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - RCLError "context is not valid" when launch shuts down first
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
