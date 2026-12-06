"""The robot's screen, served as a local web page (open http://localhost:8090 next to Gazebo).

It follows ``/delivery/status`` (each QR read moves the mission to a new state, so the screen changes
with it): a step timeline, the registered outfit (crop of the registration frame around the stored person
box, from the delivery DB ``appearance_path``) while the robot carries the medicine and searches, and at
``handover`` a medication card. The card's numbers come from the pharmacist-confirmed record
(``records_dir/<prescription_id>.json``, the prescription QR's values) and the explanation from
``/delivery/guidance`` (Gemini text that passed the number check, or the template), with its source.
A browser renders Korean without extra fonts, which OpenCV windows cannot. Plain HTML/CSS, no WebGL:
on the server Firefox runs with software rendering (Chrome froze the G210/nouveau GPU).
"""
import json
import os
import sqlite3
import threading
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

PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>약 배송 로봇</title>
<style>
*{box-sizing:border-box}body{margin:0;font-family:"Noto Sans CJK KR","Noto Sans KR",sans-serif;background:#f4f8f8;
color:#17323c;height:100vh;display:flex;flex-direction:column}
header{display:flex;justify-content:space-between;align-items:center;padding:12px 30px;background:#fff;
border-bottom:4px solid #19a38b;font-size:20px}
header .logo{display:flex;align-items:center;gap:10px;font-weight:700;font-size:22px;color:#0f6f5f}
header .cross{width:30px;height:30px;border-radius:8px;background:#19a38b;color:#fff;display:flex;align-items:center;
justify-content:center;font-size:24px;font-weight:800}#clock{font-size:20px;color:#5a7682}
#steps{display:flex;padding:18px 30px 6px;gap:0}
.st{flex:1;display:flex;flex-direction:column;align-items:center;position:relative;font-size:17px;color:#9db0b7}
.st:not(:last-child):after{content:"";position:absolute;top:16px;left:calc(50% + 20px);right:calc(-50% + 20px);
height:4px;background:#d6e2e5;border-radius:2px}
.st.done:not(:last-child):after{background:#19a38b}
.dot{width:36px;height:36px;border-radius:50%;background:#d6e2e5;color:#fff;display:flex;align-items:center;
justify-content:center;font-weight:700;margin-bottom:6px;font-size:17px}
.st.done{color:#0f6f5f}.st.done .dot{background:#19a38b}
.st.cur{color:#0f6f5f;font-weight:700}.st.cur .dot{background:#fff;border:4px solid #19a38b;color:#19a38b}
.st.fail .dot{background:#d9534f}.st.fail{color:#b53a36;font-weight:700}
main{flex:1;display:flex;gap:28px;padding:14px 30px 26px;min-height:0}
#left{flex:1.3;display:flex;flex-direction:column;justify-content:center;min-width:0}
#t{font-size:56px;font-weight:800;line-height:1.2;color:#103b46}#s{font-size:27px;color:#3d5f6a;margin-top:12px;line-height:1.4}
body.failed #t{color:#b53a36}
#nt{display:none;margin-top:22px;align-self:flex-start;font-size:19px;color:#0f6f5f;background:#e3f4ef;
border-radius:24px;padding:8px 18px}
#ref{flex:.7;display:none;flex-direction:column;align-items:center;justify-content:center;background:#fff;
border-radius:22px;padding:18px;box-shadow:0 4px 18px rgba(16,59,70,.08)}
#ref img{max-height:50vh;max-width:100%;border-radius:14px;border:4px solid #19a38b;background:#dfe9ea}
#refcap{font-size:21px;margin-top:12px;color:#0f6f5f;text-align:center;font-weight:600}
#med{display:none;margin-top:20px;background:#fff;border-radius:22px;padding:20px 26px;
box-shadow:0 4px 18px rgba(16,59,70,.08);border-left:10px solid #19a38b}
#med h3{margin:0 0 10px;font-size:26px;color:#0f6f5f}.chk{font-size:15px;color:#1f6fb2;background:#e7f1fb;
padding:3px 10px;border-radius:14px;margin-left:10px;vertical-align:middle;font-weight:600}
.drug{font-size:26px;font-weight:700;margin:6px 0 10px}
.pills{display:flex;gap:12px;flex-wrap:wrap;margin-bottom:12px}
.pill{background:#eef6f5;border-radius:14px;padding:10px 16px;font-size:24px;color:#103b46}
.pill small{display:block;font-size:15px;color:#5a7682}
#gt{font-size:22px;line-height:1.55;color:#24434d;border-top:2px dashed #d6e2e5;padding-top:12px}
</style></head><body>
<header><div class="logo"><div class="cross">+</div>가상시뮬병원 약 배송 로봇</div><div id="clock"></div></header>
<div id="steps"></div>
<main><div id="left"><div id="t">안녕하세요</div><div id="s"></div><div id="nt"></div>
<div id="med"><h3>복약 안내<span class="chk">약사 확인 정보</span></h3><div id="ml"></div><div id="gt"></div></div></div>
<div id="ref"><img id="ri" alt="기억한 옷차림"><div id="refcap"></div></div></main>
<script>
let lastRef='';
function esc(t){return String(t).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));}
function render(d){
document.body.className=d.state==='failed'?'failed':'';
document.getElementById('t').textContent=d.title;document.getElementById('s').textContent=d.subtitle;
const nt=document.getElementById('nt');nt.textContent=d.notice||'';nt.style.display=d.notice?'block':'none';
document.getElementById('steps').innerHTML=d.steps.map((name,i)=>{let c='st',dot=i+1;
 if(d.state==='failed'&&i===d.step){c+=' fail';dot='!';}
 else if(i<d.step||d.state==='done'){c+=' done';dot='✓';}else if(i===d.step)c+=' cur';
 return '<div class="'+c+'"><div class="dot">'+dot+'</div>'+esc(name)+'</div>';}).join('');
const ref=document.getElementById('ref');
if(d.reference){ref.style.display='flex';if(d.reference!==lastRef){document.getElementById('ri').src=d.reference;lastRef=d.reference;}
 document.getElementById('refcap').textContent=d.reference_caption;}else ref.style.display='none';
const m=document.getElementById('med');
if(d.meds&&d.meds.length){m.style.display='block';
 document.getElementById('ml').innerHTML=d.meds.map(x=>'<div class="drug">'+esc(x.name)+'</div><div class="pills">'+
  '<div class="pill"><small>한 번에</small>'+esc(x.dose)+'</div><div class="pill"><small>하루</small>'+esc(x.times_per_day)+'번</div>'+
  '<div class="pill"><small>언제</small>'+esc(x.timing)+'</div><div class="pill"><small>기간</small>'+esc(x.days)+'일</div></div>').join('');
 document.getElementById('gt').textContent=d.guidance?d.guidance.text:'';document.getElementById('gt').style.display=d.guidance?'block':'none';}
else m.style.display='none';}
function clock(){const n=new Date();document.getElementById('clock').textContent=
 n.getHours().toString().padStart(2,'0')+':'+n.getMinutes().toString().padStart(2,'0');}
async function tick(){clock();try{const r=await fetch('/state.json',{cache:'no-store'});render(await r.json());}catch(e){}}
clock();render(__INIT__);setInterval(tick,500);</script></body></html>"""


def step_index(state):
    for i, (_, states) in enumerate(STEPS):
        if state in states:
            return i
    return -1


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
        state, did = s["state"], s["delivery_id"]
        info = self._get_info(did) if did else {"record": None, "ref_png": None}
        rec = info["record"] or {}
        masked = mask_name(rec.get("patient", {}).get("name", ""))
        who = f"{masked}님" if masked else "환자분"
        label = LABELS.get(state, (state, ""))
        notice = ""
        if state == "idle" and s.get("reason") == "reset":
            label = ("다음 분, 어서 오세요", "처방전의 QR 코드를 화면 아래 카메라에 보여 주세요")
            notice = ""   # 화면은 맞이 문구만 (삭제는 로그·DB appearance_purged로 남는다)
        elif state == "register_appearance" and s.get("reason") == "step_back":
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
                "steps": [n for n, _ in STEPS], "step": failed_step if state == "failed" else step_index(state),
                "reference": ref, "reference_caption": caption,
                "meds": rec.get("medications", []) if show_med else [],
                "guidance": {"text": g["text"], "source": g["source"]} if (show_med and g) else None}

    def _handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith("/state.json"):
                    body, ctype = json.dumps(node.snapshot(), ensure_ascii=False).encode(), "application/json"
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
                    body, ctype = PAGE.replace("__INIT__", init).encode(), "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        return Handler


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
