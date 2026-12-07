"""The robot's screen, served as a local web page (open http://localhost:8090 next to Gazebo).

It follows ``/delivery/status`` (each QR read moves the mission to a new state, so the screen changes
with it): the steps as a yellow floor guide line along the bottom with the robot marker moving along it, the registered outfit (crop of the registration frame around the stored person
box, from the delivery DB ``appearance_path``) while the robot carries the medicine and searches, and at
``handover`` a medication card laid out like a pharmacy envelope (morning/noon/evening/bedtime boxes). The card's numbers come from the pharmacist-confirmed record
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
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
/* 병원 복도 바닥의 노란 유도선을 화면 아래에 깔고, 로봇 표시가 그 선을 따라 단계를 옮겨 간다.
   복약 안내는 약 봉투(아침·점심·저녁·자기 전 칸, 약사 도장)를 본떴다. 색: 벽 #E9ECE6, 먹 #1B2430,
   바닥 #39404A, 유도선 #F5B800, 도장 #C4372D, 봉투 #FFFFFF. 글꼴은 서버에 있는 Noto Sans CJK KR 하나. */
:root{--wall:#E9ECE6;--ink:#1B2430;--mute:#59626D;--floor:#39404A;--line:#F5B800;--seal:#C4372D;--paper:#fff;
--rule:#CDD2CB;--ease:cubic-bezier(.45,.05,.2,1)}
*{box-sizing:border-box}html,body{height:100%}
body{margin:0;font-family:"Noto Sans CJK KR","Noto Sans KR","Apple SD Gothic Neo",sans-serif;background:var(--wall);
color:var(--ink);display:flex;flex-direction:column;-webkit-font-smoothing:antialiased;word-break:keep-all}
header{display:flex;justify-content:space-between;align-items:baseline;padding:18px 44px 0;font-size:18px;
color:var(--mute)}
header b{font-weight:700;color:var(--ink)}#clock{font-variant-numeric:tabular-nums;font-size:22px;color:var(--ink)}
main{flex:1;display:flex;align-items:center;gap:48px;padding:12px 44px 20px;min-height:0}
#left{flex:1;min-width:0;display:flex;flex-direction:column;justify-content:center}
#t{font-size:clamp(40px,7.4vh,62px);font-weight:900;line-height:1.18;letter-spacing:-.02em;margin:0}
#s{font-size:clamp(22px,3.9vh,29px);line-height:1.45;color:var(--mute);margin:14px 0 0;max-width:22em}
body.failed #t{color:var(--seal)}
body.idle #t{font-size:clamp(56px,13vh,92px)}
#nt{display:none;margin-top:20px;font-size:19px;color:var(--mute)}
/* 기억한 옷차림: 꾸밈 없이 사진과 한 줄 설명 */
#ref{display:none;flex:none;flex-direction:column;align-items:flex-start;gap:12px}
#ref img{display:block;height:clamp(240px,52vh,380px);width:auto;max-width:300px;object-fit:contain;
background:#D5DAD3;border:3px solid var(--ink)}
#refcap{font-size:19px;line-height:1.4;max-width:300px}
/* 약 봉투 */
#med{display:none;position:relative;margin-top:16px;background:var(--paper);padding:16px 26px 14px;
border-top:8px solid var(--ink);max-width:860px}
.drug{font-size:27px;font-weight:700;margin:0 0 12px;padding-right:96px}
.slots{display:grid;grid-template-columns:repeat(4,1fr);border:2px solid var(--ink);margin-bottom:12px}
.slot{padding:9px 0;display:flex;align-items:center;justify-content:center;gap:10px;font-size:20px;
border-left:2px solid var(--ink);color:#9AA19A}
.slot:first-child{border-left:0}
.slot i{display:block;width:22px;height:22px;border:2px solid #B9BFB7;border-radius:50%}
.slot.on{color:var(--ink);font-weight:700}.slot.on i{background:var(--ink);border-color:var(--ink)}
.facts{display:flex;gap:40px;flex-wrap:wrap;margin:0 0 4px}
.facts div{font-size:15px;color:var(--mute)}.facts div span{display:block;font-size:26px;color:var(--ink);font-weight:700}
#gt{font-size:20px;line-height:1.55;margin:10px 0 0;padding-top:10px;border-top:1px solid var(--rule);max-width:34em}
.seal{position:absolute;top:-14px;right:22px;width:76px;height:76px;background:rgba(255,255,255,.85);border:3px solid var(--seal);border-radius:50%;
color:var(--seal);display:flex;align-items:center;justify-content:center;text-align:center;font-size:17px;
font-weight:700;line-height:1.15;transform:rotate(-9deg);opacity:.9}
body.handover main{align-items:flex-start;padding-top:10px;gap:36px}body.handover #t{font-size:clamp(34px,6vh,48px)}
body.handover #s{margin-top:6px;font-size:22px}body.handover #ref img{height:clamp(220px,46vh,330px)}
/* 바닥과 유도선 */
#floor{flex:none;height:118px;background:var(--floor);position:relative;color:#fff}
#track{position:absolute;left:44px;right:44px;top:30px;height:14px}
#track .todo{position:absolute;inset:0;background:repeating-linear-gradient(90deg,rgba(245,184,0,.38) 0 34px,transparent 34px 52px)}
#track .gone{position:absolute;left:0;top:0;bottom:0;width:0;background:var(--line);transition:width 1.4s var(--ease)}
#bot{position:absolute;top:50%;left:0;width:38px;height:38px;margin:-19px 0 0 -19px;border-radius:50%;background:#fff;
border:5px solid var(--ink);box-shadow:0 0 0 4px var(--floor);transition:left 1.4s var(--ease)}
#bot:after{content:"";position:absolute;right:-14px;top:50%;margin-top:-7px;border:7px solid transparent;border-left:9px solid #fff}
body.failed #bot{border-color:var(--seal);background:var(--seal)}body.failed #bot:after{display:none}
#stops{position:absolute;left:44px;right:44px;top:58px;display:flex}
.stop{flex:1;text-align:center;font-size:19px;color:rgba(255,255,255,.45);position:relative;padding-top:6px}
.stop.done{color:rgba(255,255,255,.78)}.stop.cur{color:#fff;font-weight:700}
.stop.fail{color:#FF9C92;font-weight:700}
@media (max-width:900px){main{flex-direction:column;align-items:stretch}#ref{flex-direction:row;align-items:flex-end}
 #ref img{height:180px}header,main{padding-left:22px;padding-right:22px}#track,#stops{left:22px;right:22px}.stop{font-size:14px}}
@media (prefers-reduced-motion:reduce){#bot,#track .gone{transition:none}}
</style></head><body>
<header><div><b>가상시뮬병원</b> 약 배송 로봇</div><div id="clock"></div></header>
<main><div id="left"><h1 id="t">안녕하세요</h1><p id="s"></p><p id="nt"></p>
<section id="med" aria-label="복약 안내"><div class="seal">약사<br>확인</div><div id="ml"></div><p id="gt"></p></section></div>
<figure id="ref" style="margin:0"><img id="ri" alt="기억한 옷차림"><figcaption id="refcap"></figcaption></figure></main>
<div id="floor" aria-hidden="true"><div id="track"><div class="todo"></div><div class="gone" id="gone"></div><div id="bot"></div></div>
<div id="stops"></div></div>
<script>
let lastRef='';const SLOT=['아침','점심','저녁','자기 전'];
function esc(t){return String(t).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));}
function $(i){return document.getElementById(i);}
function render(d){
const cls=[];if(d.state==='failed'||d.state==='cancelled')cls.push('failed');if(d.meds&&d.meds.length)cls.push('handover');if(d.state==='idle')cls.push('idle');
document.body.className=cls.join(' ');
$('t').textContent=d.title;$('s').textContent=d.subtitle;
$('nt').textContent=d.notice||'';$('nt').style.display=d.notice?'block':'none';
const n=d.steps.length,fail=d.state==='failed';
$('stops').innerHTML=d.steps.map((name,i)=>{let c='stop';
 if(fail&&i===d.step)c+=' fail';else if(i<d.step||d.state==='done')c+=' done';else if(i===d.step)c+=' cur';
 return '<div class="'+c+'">'+esc(name)+'</div>';}).join('');
// 로봇 표시: 대기 중이면 선의 시작, 그 밖에는 현재 단계 정류장 위
const pos=d.state==='done'?100:d.step<0?0:(d.step+.5)/n*100;
$('bot').style.left=pos+'%';$('gone').style.width=pos+'%';
const ref=$('ref');
if(d.reference){ref.style.display='flex';if(d.reference!==lastRef){$('ri').src=d.reference;lastRef=d.reference;}
 $('refcap').textContent=d.reference_caption;}else ref.style.display='none';
const m=$('med');
if(d.meds&&d.meds.length){m.style.display='block';
 $('ml').innerHTML=d.meds.map(x=>{
  const when=x.slots?'<div class="slots">'+SLOT.map(k=>'<div class="slot'+(x.slots.includes(k)?' on':'')+'">'+k+'<i></i></div>').join('')+'</div>':'';
  return '<p class="drug">'+esc(x.name)+'</p>'+when+'<div class="facts">'+
  '<div>한 번에<span>'+esc(x.dose)+'</span></div><div>하루<span>'+esc(x.times_per_day)+'번</span></div>'+
  '<div>언제<span>'+esc(x.timing)+'</span></div><div>기간<span>'+esc(x.days)+'일분</span></div></div>';}).join('');
 $('gt').textContent=d.guidance?d.guidance.text:'';$('gt').style.display=d.guidance?'block':'none';}
else m.style.display='none';}
function clock(){const t=new Date();$('clock').textContent=
 t.getHours().toString().padStart(2,'0')+':'+t.getMinutes().toString().padStart(2,'0');}
async function tick(){clock();try{const r=await fetch('/state.json',{cache:'no-store'});render(await r.json());}catch(e){}}
clock();render(__INIT__);setInterval(tick,500);</script></body></html>"""


def step_index(state):
    for i, (_, states) in enumerate(STEPS):
        if state in states:
            return i
    return -1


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
                "meds": [dict(m, slots=dose_slots(m.get("times_per_day"), m.get("timing")))
                         for m in rec.get("medications", [])] if show_med else [],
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
