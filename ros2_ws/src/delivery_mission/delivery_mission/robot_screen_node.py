"""The robot's screen, served as a local web page (open http://localhost:8090 next to Gazebo).

It follows ``/delivery/status`` (each QR read moves the mission to a new state, so the screen changes
with it): the steps as a yellow floor guide line along the bottom with the robot marker moving along it, the registered outfit (crop of the registration frame around the stored person
box, from the delivery DB ``appearance_path``) while the robot carries the medicine and searches, and at
``handover`` a sequence: identity check with the registered outfit and [네/아니요] (auto-confirms after
CONFIRM_S seconds, nobody presses in the simulation), a medication card laid out like a pharmacy envelope
(morning/noon/evening/bedtime boxes), one instruction per page, and "다 이해하셨나요?". While the robot
moves, the screen shows one big line and an icon in the state colour (blue moving, yellow waiting, green
done, red problem) so it reads from a distance. Small trust marks (pharmacist-confirmed, privacy) stay
on top. Optional: ``?sound=1`` beeps on each state change, ``?tts=1`` reads the text aloud
(speechSynthesis; needs a Korean voice in the browser). Button presses only go to the log (POST /answer);
they do not change the mission. The card's numbers come from the pharmacist-confirmed record
(``records_dir/<prescription_id>.json``, the prescription QR's values) and the explanation from
``/delivery/guidance`` (Gemini text that passed the number check, or the template), with its source.
The page itself lives in ``web/`` (index.html, style.css, app.js; installed to share/delivery_mission/web)
so the design is edited there; this node only fills the first state and the handover timing into
index.html and serves the files (read on every request).
A browser renders Korean without extra fonts, which OpenCV windows cannot. Plain HTML/CSS, no WebGL:
on the server Firefox runs with software rendering (Chrome froze the G210/nouveau GPU).
"""
import json
import os
import sqlite3
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from delivery_interfaces.msg import DeliveryStatus

# Patient-facing text per mission state ({n} = masked patient name + "님", or "환자분").
LABELS = {
    "idle": ("안녕하세요", "처방전의 QR 코드를 화면 아래 카메라에 보여 주세요"),
    "scan_prescription": ("처방전을 확인하고 있어요", "잠시만 기다려 주세요"),
    "register_appearance": ("{n}, 반가워요", "약을 가져다 드릴 때 알아볼 수 있도록 옷차림을 기억할게요"),
    "to_pharmacy": ("약을 가지러 약국에 가요", "{n}은 대기실에서 기다려 주세요"),
    "wait_ready": ("약을 준비하고 있어요", "약사 선생님이 약을 조제하고 있어요"),
    "scan_bag": ("약을 확인하고 있어요", "처방전과 같은 약인지 한 번 더 확인해요"),
    "to_waiting_room": ("약을 가지고 가고 있어요", "곧 대기실에 도착해요"),
    "search_move": ("{n}을 찾고 있어요", "기억해 둔 옷차림으로 찾고 있어요"),
    "search_observe": ("{n}을 찾고 있어요", "기억해 둔 옷차림으로 찾고 있어요"),
    "plan_approach": ("{n}, 찾았어요", "지금 가고 있어요"),
    "approaching": ("{n}, 찾았어요", "지금 가고 있어요"),
    "verify_target": ("{n}이 맞는지 확인할게요", "가까이에서 한 번 더 볼게요"),
    "handover": ("{n}, 약을 받아 주세요", "아래 복약 안내를 꼭 확인해 주세요"),
    "done": ("약 전달을 마쳤어요", "{n}, 약 잘 챙겨 드시고 안녕히 가세요"),
    "failed": ("약을 전해 드리지 못했어요", "가까운 직원에게 문의해 주세요"),
    "cancelled": ("배송이 취소되었어요", "가까운 직원에게 문의해 주세요"),
}
# Timeline steps shown on the screen and the mission states that belong to each.
STEPS = [
    ("접수", ("scan_prescription", "register_appearance")),
    ("약국", ("to_pharmacy", "wait_ready", "scan_bag")),
    ("약 가져오기", ("to_waiting_room",)),
    ("찾아가기", ("search_move", "search_observe", "plan_approach", "approaching", "verify_target")),
    ("약 전달", ("handover",)),
    ("완료", ("done",)),
]
SHOW_REFERENCE = {s for _, states in STEPS[1:4] for s in states} | {"register_appearance", "handover"}

# 상태 색: 파랑 = 이동, 노랑 = 기다림(환자 앞·준비 중), 초록 = 완료, 빨강 = 문제.
TONES = {
    "move": ("to_pharmacy", "to_waiting_room", "search_move", "search_observe", "plan_approach", "approaching"),
    "done": ("done",),
    "problem": ("failed", "cancelled"),
}
# 이동 중(멀리서 보는 화면): 큰 한 줄 + 그림 하나. 나머지 상태는 가까이서 보는 자세한 화면.
FAR = {
    "to_pharmacy": ("pharmacy", "약을 가지러 가는 중입니다", "길을 비켜 주세요"),
    "to_waiting_room": ("bag", "약 배달 중입니다", "길을 비켜 주세요"),
    "plan_approach": ("person", "{n}께 가고 있어요", "그 자리에서 기다려 주세요"),
    "approaching": ("person", "{n}께 가고 있어요", "그 자리에서 기다려 주세요"),
}
# 약 전달 화면의 순서(초, 화면 시계 기준). 본인 확인 → 약 봉투 → 한 장에 하나씩 → 다 이해하셨나요?
CONFIRM_S, ENVELOPE_S, PAGE_S = 3, 6, 3

WEB_FILES = {"index.html": "text/html; charset=utf-8", "style.css": "text/css; charset=utf-8",
             "app.js": "text/javascript; charset=utf-8"}


def step_index(state):
    for i, (_, states) in enumerate(STEPS):
        if state in states:
            return i
    return -1


def tone(state):
    for name, states in TONES.items():
        if state in states:
            return name
    return "wait"


def far_view(state, who):
    """이동 중 화면(그림, 큰 한 줄, 작은 한 줄) 또는 None(가까이서 보는 화면)."""
    if state not in FAR:
        return None
    icon, big, small = FAR[state]
    return {"icon": icon, "title": big.replace("{n}", who), "subtitle": small.replace("{n}", who)}


def handover_pages(record):
    """복약 안내를 한 장에 하나씩. 숫자는 약사 확인 기록(record)에서만 가져온다."""
    pages = []
    for m in record.get("medications", []):
        pages.append({"big": f"하루 {m.get('times_per_day')}번, {m.get('timing')}",
                      "small": f"한 번에 {m.get('dose')}씩 드세요"})
        pages.append({"big": f"{m.get('days')}일 동안 드세요", "small": m.get("name", "")})
    for c in record.get("cautions", []):
        pages.append({"big": c, "small": "꼭 기억해 주세요"})
    return pages


def trust_marks(state, reason, has_record):
    """화면 위에 늘 작게 보이는 안전 장치 표시."""
    marks = ["옷차림 사진은 전달 뒤 삭제"]   # 초기화 뒤에도 처음 화면과 같게(사용자 요청 2026-12-07)
    if has_record and state not in ("idle", "scan_prescription"):
        marks.insert(0, "약사 확인 처방")
    if step_index(state) >= 2:
        marks.insert(1 if has_record else 0, "약 봉투 대조 완료")
    return marks


def dose_slots(times_per_day, timing):
    """약 봉투의 복용 칸(아침·점심·저녁·자기 전) 중 칠할 칸. 기록만으로 정해지지 않으면 None(칸 없이 '하루 N번'만).

    하루 2번은 아침·저녁인지 다른 조합인지 기록에 없으므로 칸을 추측하지 않는다.
    """
    try:
        n = int(times_per_day)
    except (TypeError, ValueError):
        return None
    bedtime = "자기 전" in str(timing)
    if n == 1 and bedtime:
        return ["자기 전"]
    if n == 3 and not bedtime:
        return ["아침", "점심", "저녁"]
    if n == 4:
        return ["아침", "점심", "저녁", "자기 전"]
    return None


def mask_name(name):
    """가상환자 김초록 -> 김*록 (screen shows a masked name only)."""
    n = name.split()[-1] if name else ""
    return n[0] + "*" * (len(n) - 2) + n[-1] if len(n) >= 3 else n


class Screen(Node):
    def __init__(self):
        super().__init__("robot_screen")
        self.declare_parameter("port", 8090)
        self.declare_parameter("db_path", "")
        self.declare_parameter("records_dir", "data/examples/records")
        self.state = {"state": "idle", "delivery_id": "", "reason": ""}
        self.last_failed_step = -1
        self.since = time.monotonic()   # when the screen state last changed (handover page timing)
        self.guidance = {}
        self.info = {}        # delivery_id -> {"record": dict|None, "ref_png": bytes|None}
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
            prev = self.state["state"]
            if msg.state == "failed":
                self.last_failed_step = max(step_index(prev), 0)
            if (msg.state, msg.delivery_id) != (prev, self.state["delivery_id"]):
                self.since = time.monotonic()
            self.state = {"state": msg.state, "delivery_id": msg.delivery_id, "reason": msg.reason}

    def _on_guidance(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.guidance[d.get("delivery_id", "")] = d

    def _load_info(self, did):
        """Record (pharmacist-confirmed values) and the registration crop, from the delivery DB."""
        info = {"record": None, "ref_png": None}
        db = self.get_parameter("db_path").value
        if not did or not db or not os.path.exists(db):
            return info
        try:
            con = sqlite3.connect(f"file:{db}?mode=ro", uri=True, timeout=1)
            row = con.execute("select prescription_id, appearance_path from deliveries where delivery_id=?",
                              (did,)).fetchone()
            con.close()
        except sqlite3.Error:
            return info
        if not row:
            return info
        rx, app = row
        rec_path = os.path.join(self.get_parameter("records_dir").value, f"{rx}.json")
        if os.path.exists(rec_path):
            with open(rec_path, encoding="utf-8") as f:
                info["record"] = json.load(f)
        if app and os.path.exists(app):
            info["ref_png"] = reference_crop(app)
        return info

    def _get_info(self, did):
        with self.lock:
            cached = self.info.get(did)
        if cached and cached["ref_png"] is not None and cached["record"] is not None:
            return cached
        info = self._load_info(did)
        with self.lock:
            self.info[did] = info
        return info

    def snapshot(self):
        with self.lock:
            s = dict(self.state)
            g = self.guidance.get(s["delivery_id"])
            failed_step = self.last_failed_step
            since = self.since
        state, did = s["state"], s["delivery_id"]
        info = self._get_info(did) if did else {"record": None, "ref_png": None}
        rec = info["record"] or {}
        masked = mask_name(rec.get("patient", {}).get("name", ""))
        who = f"{masked}님" if masked else "환자분"
        label = LABELS.get(state, (state, ""))
        notice = ""
        # 초기화(idle/reset) 뒤에는 맨 처음 화면과 똑같이 보인다(사용자 요청 2026-12-07).
        # 삭제는 로그·DB appearance_purged로 남는다.
        if state == "register_appearance" and s.get("reason") == "step_back":
            label = ("{n}, 반가워요", "한 걸음 뒤로 물러나 주세요. 옷차림을 기억할게요")
        title, sub = (t.replace("{n}", who) for t in label)
        show_med = state == "handover" and rec   # 완료 화면에는 복약 카드를 띄우지 않는다
        ref = None
        if info["ref_png"] is not None and state in SHOW_REFERENCE:
            ref = f"/ref.png?id={did}"
        if state in STEPS[3][1]:
            caption = f"이 옷차림의 {who}을 찾고 있어요"
        elif state == "handover":
            caption = f"{who}, 맞으시죠?"
        else:
            caption = f"{who}의 옷차림을 기억했어요"
        return {"state": state, "title": title, "subtitle": sub, "notice": notice, "delivery_id": did,
                "tone": tone(state), "far": far_view(state, who), "who": who,
                "marks": trust_marks(state, s.get("reason", ""), bool(rec)),
                "pages": handover_pages(rec) if show_med else [],
                "since": round(since, 3), "elapsed": round(time.monotonic() - since, 3),
                "steps": [n for n, _ in STEPS], "step": failed_step if state == "failed" else step_index(state),
                "reference": ref, "reference_caption": caption,
                "meds": [dict(m, slots=dose_slots(m.get("times_per_day"), m.get("timing")))
                         for m in rec.get("medications", [])] if show_med else [],
                "guidance": {"text": g["text"], "source": g["source"]} if (show_med and g) else None}

    def _handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith("/state.json"):
                    body, ctype = json.dumps(node.snapshot(), ensure_ascii=False).encode(), "application/json"
                elif self.path.startswith("/fonts/"):
                    body = font_bytes(urlparse(self.path).path[len("/fonts/"):])
                    if body is None:
                        self.send_response(404)
                        self.end_headers()
                        return
                    ctype = "font/woff2"
                elif self.path.startswith("/web/"):
                    name = urlparse(self.path).path[len("/web/"):]
                    body = web_bytes(name) if name != "index.html" else None
                    if body is None:
                        self.send_response(404)
                        self.end_headers()
                        return
                    ctype = WEB_FILES[name]
                elif self.path.startswith("/ref.png"):
                    did = parse_qs(urlparse(self.path).query).get("id", [""])[0]
                    png = node._get_info(did)["ref_png"] if did else None
                    if png is None:
                        self.send_response(404)
                        self.end_headers()
                        return
                    body, ctype = png, "image/png"
                else:
                    init = json.dumps(node.snapshot(), ensure_ascii=False).replace("</", "<\\/")
                    timing = json.dumps({"confirm": CONFIRM_S, "envelope": ENVELOPE_S, "page": PAGE_S})
                    html = web_bytes("index.html").decode("utf-8")
                    body = html.replace("__INIT__", init).replace("__TIMING__", timing).encode()
                    ctype = "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                if not self.path.startswith("/answer"):
                    self.send_response(404)
                    self.end_headers()
                    return
                n = min(int(self.headers.get("Content-Length", 0) or 0), 4096)
                try:
                    d = json.loads(self.rfile.read(n) or b"{}")
                except ValueError:
                    d = {}
                # 시뮬레이션에서는 누르는 사람이 없다. 누르면 기록만 남기고 배송 흐름은 바꾸지 않는다.
                node.get_logger().info(f"screen answer: {d.get('delivery_id', '')} {d.get('answer', '')}")
                self.send_response(204)
                self.end_headers()

            def log_message(self, *args):
                pass

        return Handler


def share_dir(sub):
    """Installed share/delivery_mission/<sub> (fonts, web), or the source tree's <sub>/ (tests, preview)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        d = os.path.join(get_package_share_directory("delivery_mission"), sub)
        if os.path.isdir(d):
            return d
    except Exception:  # noqa: BLE001 - not installed (tests, preview)
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), sub)


def font_dir():
    """Pretendard woff2 files (fonts/)."""
    return share_dir("fonts")


def web_bytes(name):
    """Bytes of a screen file in web/ (index.html, style.css, app.js), or None. Read on every request,
    so a design edit in the installed web/ shows on reload."""
    if name not in WEB_FILES:
        return None
    path = os.path.join(share_dir("web"), name)
    if not os.path.isfile(path):
        return None
    with open(path, "rb") as f:
        return f.read()


def font_bytes(name):
    """Bytes of a bundled font file, or None. Only plain *.woff2 names (no paths)."""
    if not name.endswith(".woff2") or "/" in name or "\\" in name or name.startswith("."):
        return None
    path = os.path.join(font_dir(), name)
    if not os.path.isfile(path):
        return None
    with open(path, "rb") as f:
        return f.read()


def reference_crop(appearance_json):
    """PNG bytes of the registration frame cropped to the person box (with a margin), or None."""
    try:
        import cv2
        with open(appearance_json, encoding="utf-8") as f:
            a = json.load(f)
        img = cv2.imread(os.path.join(os.path.dirname(appearance_json), "reference.png"))
        if img is None:
            return None
        h, w = img.shape[:2]
        x0, y0, x1, y1 = [int(v) for v in a["bbox"]]
        mx, my = int((x1 - x0) * 0.25), int((y1 - y0) * 0.05)
        crop = img[max(0, y0 - my):min(h, y1 + my), max(0, x0 - mx):min(w, x1 + mx)]
        ok, buf = cv2.imencode(".png", crop)
        return buf.tobytes() if ok else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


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
