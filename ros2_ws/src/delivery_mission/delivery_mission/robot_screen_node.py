"""The robot's screen, served as a local web page (open http://localhost:8090 next to Gazebo).

It follows ``/delivery/status`` (each QR read moves the mission to a new state, so the screen changes
with it) and shows the medication guidance from ``/delivery/guidance`` once the mission reaches
``handover``. A browser renders Korean without extra fonts, which OpenCV windows cannot.
"""
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from delivery_interfaces.msg import DeliveryStatus

LABELS = {
    "idle": ("대기 중", "처방전 QR을 보여 주세요"),
    "scan_prescription": ("처방전 확인", "처방전 QR을 읽고 있어요"),
    "register_appearance": ("환자 등록", "잠시 카메라를 봐 주세요"),
    "to_pharmacy": ("약국으로 이동", "약을 받으러 가요"),
    "wait_ready": ("조제 대기", "약사가 약을 준비하고 있어요"),
    "scan_bag": ("약 봉투 확인", "봉투 QR과 처방전을 대조해요"),
    "to_waiting_room": ("대기실로 이동", "약을 가지고 돌아가요"),
    "search_move": ("환자 찾는 중", "등록한 외형으로 찾고 있어요"),
    "search_observe": ("환자 찾는 중", "등록한 외형으로 찾고 있어요"),
    "plan_approach": ("환자에게 이동", ""),
    "approaching": ("환자에게 이동", ""),
    "verify_target": ("환자 확인", "가까이에서 다시 확인해요"),
    "handover": ("약 전달", "아래 복약 안내를 확인하세요"),
    "done": ("전달 완료", "쾌차하세요"),
    "failed": ("전달 실패", "직원에게 문의하세요"),
    "cancelled": ("배송 취소", ""),
}

PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>배송 로봇 화면</title>
<style>body{margin:0;font-family:sans-serif;background:#0f2a3a;color:#fff;display:flex;flex-direction:column;
height:100vh;justify-content:center;align-items:center;text-align:center}
#t{font-size:64px;font-weight:700}#s{font-size:30px;opacity:.85;margin-top:12px}
#g{display:none;margin:36px 48px 0;padding:28px 36px;background:#fff;color:#123;border-radius:18px;
font-size:30px;line-height:1.5;max-width:900px}#src{font-size:16px;color:#678;margin-top:12px}
#id{position:fixed;bottom:12px;right:18px;font-size:14px;opacity:.6}</style></head><body>
<div id="t">-</div><div id="s"></div><div id="g"><div id="gt"></div><div id="src"></div></div><div id="id"></div>
<script>
async function tick(){try{const r=await fetch('/state.json',{cache:'no-store'});const d=await r.json();
document.getElementById('t').textContent=d.title;document.getElementById('s').textContent=d.subtitle;
const g=document.getElementById('g');
if(d.guidance){g.style.display='block';document.getElementById('gt').textContent=d.guidance.text;
document.getElementById('src').textContent=d.guidance.source==='llm'?'AI 안내 (약사 확인 값과 대조됨)':'표준 안내문';}
else g.style.display='none';document.getElementById('id').textContent=d.delivery_id||'';}catch(e){}}
setInterval(tick,500);tick();</script></body></html>"""


class Screen(Node):
    def __init__(self):
        super().__init__("robot_screen")
        self.declare_parameter("port", 8090)
        self.state = {"state": "idle", "delivery_id": "", "reason": ""}
        self.guidance = {}
        self.lock = threading.Lock()
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(DeliveryStatus, "/delivery/status", self._on_status, latched)
        self.create_subscription(String, "/delivery/guidance", self._on_guidance, latched)
        port = self.get_parameter("port").value
        self.http = ThreadingHTTPServer(("127.0.0.1", port), self._handler())
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        self.get_logger().info(f"robot screen: http://localhost:{port}")

    def _on_status(self, msg):
        with self.lock:
            self.state = {"state": msg.state, "delivery_id": msg.delivery_id, "reason": msg.reason}

    def _on_guidance(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.guidance[d.get("delivery_id", "")] = d

    def snapshot(self):
        with self.lock:
            s = dict(self.state)
            g = self.guidance.get(s["delivery_id"])
        title, sub = LABELS.get(s["state"], (s["state"], ""))
        show = s["state"] in ("handover", "done") and g is not None
        return {"title": title, "subtitle": sub, "delivery_id": s["delivery_id"],
                "guidance": {"text": g["text"], "source": g["source"]} if show else None}

    def _handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith("/state.json"):
                    body, ctype = json.dumps(node.snapshot(), ensure_ascii=False).encode(), "application/json"
                else:
                    body, ctype = PAGE.encode(), "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        return Handler


def main():
    rclpy.init()
    node = Screen()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - RCLError "context is not valid" when launch shuts down first
        if rclpy.ok():
            raise
    finally:
        node.http.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
