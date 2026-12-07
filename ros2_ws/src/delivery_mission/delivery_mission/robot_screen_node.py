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

PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>약 배송 로봇</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
/* 화면 아래는 병원 복도 바닥과 유도선, 로봇 표시가 선을 따라 단계를 옮겨 간다. 유도선과 이동 화면의 색이
   상태를 말한다: 파랑 이동, 노랑 기다림, 초록 완료, 빨강 문제. 복약 안내는 약 봉투(아침·점심·저녁·자기 전,
   약사 도장)를 본떴고, 약 전달 때는 본인 확인 → 약 봉투 → 한 장에 하나씩 → '다 이해하셨나요?' 순서로 넘긴다.
   글꼴은 서버에 있는 Noto Sans CJK KR 하나. 서버 Firefox는 소프트웨어 렌더링이라 그림자·필터·WebGL을 쓰지 않는다. */
:root{--wall:#E9ECE6;--ink:#1B2430;--mute:#59626D;--floor:#39404A;--move:#1F5FD6;--wait:#F5B800;--done:#1E8F4E;
--prob:#C4372D;--paper:#fff;--rule:#CDD2CB;--tone:var(--wait);--ease:cubic-bezier(.45,.05,.2,1)}
body.t-move{--tone:var(--move)}body.t-done{--tone:var(--done)}body.t-problem{--tone:var(--prob)}
*{box-sizing:border-box}html,body{height:100%}
body{margin:0;font-family:"Noto Sans CJK KR","Noto Sans KR","Apple SD Gothic Neo",sans-serif;background:var(--wall);
color:var(--ink);display:flex;flex-direction:column;-webkit-font-smoothing:antialiased;word-break:keep-all}
header{display:flex;justify-content:space-between;align-items:center;gap:24px;padding:16px 44px 0;font-size:18px;
color:var(--mute)}
header b{font-weight:700;color:var(--ink)}#right{display:flex;align-items:center;gap:22px}
#marks{display:flex;gap:18px;font-size:16px;color:var(--ink)}
#marks span{display:flex;align-items:center;gap:7px}
#marks span:before{content:"\\2713";color:var(--done);font-weight:900}
#clock{font-variant-numeric:tabular-nums;font-size:22px;color:var(--ink)}
main{flex:1;display:flex;align-items:center;gap:48px;padding:12px 44px 20px;min-height:0;position:relative}
#left{flex:1;min-width:0;display:flex;flex-direction:column;justify-content:center}
#t{font-size:clamp(40px,7.4vh,62px);font-weight:900;line-height:1.18;letter-spacing:-.02em;margin:0}
#s{font-size:clamp(22px,3.9vh,29px);line-height:1.45;color:var(--mute);margin:14px 0 0;max-width:22em}
body.t-problem #t{color:var(--prob)}body.t-done #t{color:var(--done)}body.idle #t{font-size:clamp(56px,13vh,92px)}
#nt{display:none;margin-top:20px;font-size:19px;color:var(--mute)}
/* 기억한 옷차림 */
#ref{display:none;flex:none;flex-direction:column;align-items:flex-start;gap:12px;margin:0}
#ref img,#cf img{display:block;width:auto;object-fit:contain;background:#D5DAD3;border:3px solid var(--ink)}
#ref img{height:clamp(240px,52vh,380px);max-width:300px}
#refcap{font-size:19px;line-height:1.4;max-width:300px}
/* 이동 중: 멀리서도 읽히는 한 줄 */
#far{display:none;position:absolute;inset:0;background:var(--tone);color:#fff;align-items:center;gap:56px;
padding:0 72px}
#far svg{flex:none;width:clamp(120px,26vh,190px);height:auto}
#far h2{margin:0;font-size:clamp(52px,11.5vh,92px);font-weight:900;line-height:1.12;letter-spacing:-.02em}
#far p{margin:16px 0 0;font-size:clamp(30px,6.4vh,48px);font-weight:700;opacity:.92}
body.far #far{display:flex}body.far #left,body.far #ref{visibility:hidden}
/* 약 전달: 장면 하나씩 */
#hv{display:none;flex:1;min-width:0;align-self:stretch}body.hv #hv{display:flex}body.hv #left,body.hv #ref{display:none}
.pg{display:none;flex:1;min-width:0}.pg.on{display:flex}
#cf{align-items:center;gap:48px}#cf .q{flex:1}
#cf img{height:clamp(220px,48vh,340px);max-width:260px}
h2.big{margin:0;font-size:clamp(46px,10vh,78px);font-weight:900;line-height:1.15;letter-spacing:-.02em}
p.sub{margin:14px 0 0;font-size:clamp(22px,4.2vh,30px);color:var(--mute);line-height:1.45}
.btns{display:flex;gap:18px;margin-top:30px}
.btns button{font:inherit;font-size:30px;font-weight:700;min-width:170px;padding:14px 30px;border:3px solid var(--ink);
background:var(--paper);color:var(--ink);cursor:pointer}
.btns button.yes{background:var(--ink);color:#fff}
.btns button:focus-visible{outline:4px solid var(--move);outline-offset:3px}
.auto{margin-top:16px;font-size:19px;color:var(--mute)}
#one{flex-direction:column;justify-content:center}#one .cnt{font-size:19px;color:var(--mute);margin:0 0 14px}
#one h2.big{font-size:clamp(52px,12vh,96px)}
#end,#no{flex-direction:column;justify-content:center}
#env{flex-direction:column;justify-content:flex-start;padding-top:4px}
#env h2{margin:0;font-size:clamp(30px,5.4vh,42px);font-weight:900}
/* 약 봉투 */
#med{position:relative;margin-top:16px;background:var(--paper);padding:16px 26px 14px;
border-top:8px solid var(--ink);max-width:900px}
.drug{font-size:27px;font-weight:700;margin:0 0 12px;padding-right:96px}
.slots{display:grid;grid-template-columns:repeat(4,1fr);border:2px solid var(--ink);margin-bottom:12px}
.slot{padding:9px 0;display:flex;align-items:center;justify-content:center;gap:10px;font-size:20px;
border-left:2px solid var(--ink);color:#9AA19A}
.slot:first-child{border-left:0}
.slot i{display:block;width:22px;height:22px;border:2px solid #B9BFB7;border-radius:50%}
.slot.on{color:var(--ink);font-weight:700}.slot.on i{background:var(--ink);border-color:var(--ink)}
.facts{display:flex;gap:40px;flex-wrap:wrap;margin:0 0 4px}
.facts div{font-size:15px;color:var(--mute)}.facts div span{display:block;font-size:26px;color:var(--ink);font-weight:700}
#gt{font-size:20px;line-height:1.55;margin:10px 0 0;padding-top:10px;border-top:1px solid var(--rule);max-width:36em}
.seal{position:absolute;top:-14px;right:22px;width:76px;height:76px;background:rgba(255,255,255,.85);
border:3px solid var(--prob);border-radius:50%;color:var(--prob);display:flex;align-items:center;justify-content:center;
text-align:center;font-size:17px;font-weight:700;line-height:1.15;transform:rotate(-9deg)}
/* 바닥과 유도선 */
#floor{flex:none;height:118px;background:var(--floor);position:relative;color:#fff}
#track{position:absolute;left:44px;right:44px;top:30px;height:14px;color:var(--tone)}
#track .todo{position:absolute;inset:0;opacity:.4;
background:repeating-linear-gradient(90deg,currentColor 0 34px,transparent 34px 52px)}
#track .gone{position:absolute;left:0;top:0;bottom:0;width:0;background:currentColor;transition:width 1.4s var(--ease)}
#bot{position:absolute;top:50%;left:0;width:38px;height:38px;margin:-19px 0 0 -19px;border-radius:50%;background:#fff;
border:5px solid var(--ink);box-shadow:0 0 0 4px var(--floor);transition:left 1.4s var(--ease)}
#bot:after{content:"";position:absolute;right:-14px;top:50%;margin-top:-7px;border:7px solid transparent;border-left:9px solid #fff}
body.t-problem #bot{border-color:var(--prob);background:var(--prob)}body.t-problem #bot:after{display:none}
#stops{position:absolute;left:44px;right:44px;top:58px;display:flex}
.stop{flex:1;text-align:center;font-size:19px;color:rgba(255,255,255,.45);padding-top:6px}
.stop.done{color:rgba(255,255,255,.78)}.stop.cur{color:#fff;font-weight:700}.stop.fail{color:#FF9C92;font-weight:700}
@media (max-width:900px){main{flex-direction:column;align-items:stretch}#ref{flex-direction:row;align-items:flex-end}
 #ref img{height:180px}header,main{padding-left:22px;padding-right:22px}#track,#stops{left:22px;right:22px}.stop{font-size:14px}
 header{flex-wrap:wrap}#marks{flex-wrap:wrap;gap:4px 14px;font-size:14px}#far{flex-direction:column;justify-content:center;gap:20px}
 #cf{flex-direction:column;align-items:flex-start}}
@media (prefers-reduced-motion:reduce){#bot,#track .gone{transition:none}}
</style></head><body>
<header><div><b>가상시뮬병원</b> 약 배송 로봇</div><div id="right"><div id="marks"></div><div id="clock"></div></div></header>
<main><div id="left"><h1 id="t">안녕하세요</h1><p id="s"></p><p id="nt"></p></div>
<figure id="ref"><img id="ri" alt="기억한 옷차림"><figcaption id="refcap"></figcaption></figure>
<div id="hv">
 <section class="pg" id="cf"><div class="q"><h2 class="big" id="cfq"></h2><p class="sub">등록할 때 기억한 옷차림이에요</p>
  <div class="btns"><button class="yes" id="yes">네</button><button id="nob">아니요</button></div><p class="auto" id="auto"></p></div>
  <img id="cfi" alt="등록할 때 기억한 옷차림"></section>
 <section class="pg" id="env"><h2 id="envt"></h2>
  <div id="med" aria-label="복약 안내"><div class="seal">약사<br>확인</div><div id="ml"></div><p id="gt"></p></div></section>
 <section class="pg" id="one"><p class="cnt" id="cnt"></p><h2 class="big" id="ob"></h2><p class="sub" id="os"></p></section>
 <section class="pg" id="end"><h2 class="big" id="endq">다 이해하셨나요?</h2><p class="sub" id="ends">궁금한 점은 약국에 물어봐 주세요</p>
  <div class="btns" id="endb"><button class="yes" id="ok">확인</button></div></section>
 <section class="pg" id="no"><h2 class="big">직원을 불러 드릴게요</h2><p class="sub">그 자리에서 잠시 기다려 주세요</p></section>
</div>
<div id="far"><svg id="fi" viewBox="0 0 100 100" aria-hidden="true"></svg><div><h2 id="ft"></h2><p id="fs"></p></div></div>
</main>
<div id="floor" aria-hidden="true"><div id="track"><div class="todo"></div><div class="gone" id="gone"></div><div id="bot"></div></div>
<div id="stops"></div></div>
<script>
const Q=new URLSearchParams(location.search),SOUND=Q.get('sound')==='1',TTS=Q.get('tts')==='1';
const SLOT=['아침','점심','저녁','자기 전'],CONFIRM=__CONFIRM_S__,ENVELOPE=__ENVELOPE_S__,PAGE=__PAGE_S__;
const ICON={pharmacy:'<rect x="8" y="8" width="84" height="84" rx="10" fill="none" stroke="#fff" stroke-width="7"/><path d="M50 26v48M26 50h48" stroke="#fff" stroke-width="13"/>',
bag:'<path d="M22 30h56l-5 62H27z" fill="none" stroke="#fff" stroke-width="7" stroke-linejoin="round"/><path d="M36 30c0-14 28-14 28 0" fill="none" stroke="#fff" stroke-width="7"/><path d="M50 48v30M35 63h30" stroke="#fff" stroke-width="9"/>',
person:'<circle cx="50" cy="24" r="14" fill="#fff"/><path d="M24 94V62c0-14 12-22 26-22s26 8 26 22v32" fill="#fff"/>'};
let lastRef='',lastState='',lastTone='',hv={key:'',t0:0,skip:0,answer:''},said='',D=null;
function esc(t){return String(t).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));}
function $(i){return document.getElementById(i);}
function now(){return Date.now()/1000;}
function beep(){if(!SOUND)return;try{const a=new (window.AudioContext||window.webkitAudioContext)(),o=a.createOscillator(),g=a.createGain();
 o.frequency.value=lastTone==='problem'?330:880;g.gain.setValueAtTime(.18,a.currentTime);g.gain.exponentialRampToValueAtTime(.001,a.currentTime+.35);
 o.connect(g);g.connect(a.destination);o.start();o.stop(a.currentTime+.36);}catch(e){}}
function say(t){if(!TTS||!t||t===said||!window.speechSynthesis)return;said=t;speechSynthesis.cancel();
 const u=new SpeechSynthesisUtterance(t);u.lang='ko-KR';u.rate=.9;speechSynthesis.speak(u);}
function answer(a){hv.answer=a;fetch('/answer',{method:'POST',body:JSON.stringify({delivery_id:D&&D.delivery_id,answer:a})}).catch(()=>{});draw();}
$('yes').onclick=()=>{hv.skip=Math.max(hv.skip,CONFIRM-(now()-hv.t0));answer('yes');};
$('nob').onclick=()=>answer('no');$('ok').onclick=()=>answer('understood');
function show(id){for(const p of document.querySelectorAll('.pg'))p.classList.toggle('on',p.id===id);}
function drawHandover(d){
 const t=now()-hv.t0+hv.skip,pages=d.pages||[],P=pages.length;
 if(hv.answer==='no'){show('no');say('직원을 불러 드릴게요');return;}
 if(t<CONFIRM&&hv.answer!=='yes'){show('cf');$('auto').textContent=Math.ceil(CONFIRM-t)+'초 뒤에 자동으로 넘어가요';say($('cfq').textContent);return;}
 if(t<CONFIRM+ENVELOPE){show('env');say(d.guidance?d.guidance.text:$('envt').textContent);return;}
 const k=Math.floor((t-CONFIRM-ENVELOPE)/PAGE);
 if(k<P){show('one');$('cnt').textContent=(k+1)+' / '+P;$('ob').textContent=pages[k].big;$('os').textContent=pages[k].small;
  say(pages[k].big);return;}
 show('end');const ok=hv.answer==='understood';$('endq').textContent=ok?'확인했어요':'다 이해하셨나요?';
 $('ends').textContent=ok?'약 잘 챙겨 드세요':'궁금한 점은 약국에 물어봐 주세요';$('endb').style.display=ok?'none':'flex';
 say($('endq').textContent);}
function render(d){D=d;
 if(d.state==='handover'){const key=d.delivery_id+'@'+d.since;if(hv.key!==key)hv={key:key,t0:now()-d.elapsed,skip:0,answer:''};}
 if(d.state!==lastState){if(lastState)beep();lastState=d.state;if(d.state!=='handover')say(d.far?d.far.title:d.title);}
 lastTone=d.tone;const hand=d.state==='handover'&&d.meds&&d.meds.length;
 const cls=['t-'+d.tone];if(d.far)cls.push('far');if(hand)cls.push('hv');if(d.state==='idle')cls.push('idle');
 document.body.className=cls.join(' ');
 $('t').textContent=d.title;$('s').textContent=d.subtitle;
 $('nt').textContent=d.notice||'';$('nt').style.display=d.notice?'block':'none';
 $('marks').innerHTML=(d.marks||[]).map(m=>'<span>'+esc(m)+'</span>').join('');
 if(d.far){$('fi').innerHTML=ICON[d.far.icon]||'';$('ft').textContent=d.far.title;$('fs').textContent=d.far.subtitle;}
 const n=d.steps.length,fail=d.tone==='problem';
 $('stops').innerHTML=d.steps.map((name,i)=>{let c='stop';
  if(fail&&i===d.step)c+=' fail';else if(i<d.step||d.state==='done')c+=' done';else if(i===d.step)c+=' cur';
  return '<div class="'+c+'">'+esc(name)+'</div>';}).join('');
 const pos=d.state==='done'?100:d.step<0?0:(d.step+.5)/n*100;
 $('bot').style.left=pos+'%';$('gone').style.width=pos+'%';
 const ref=$('ref');
 if(d.reference&&d.reference!==lastRef){$('ri').src=d.reference;$('cfi').src=d.reference;lastRef=d.reference;}
 if(d.reference&&!hand){ref.style.display='flex';$('refcap').textContent=d.reference_caption;}else ref.style.display='none';
 $('cfi').style.display=d.reference?'block':'none';
 if(hand){$('cfq').textContent=d.who+' 맞으신가요?';$('envt').textContent=d.title;
  $('ml').innerHTML=d.meds.map(x=>{
   const when=x.slots?'<div class="slots">'+SLOT.map(k=>'<div class="slot'+(x.slots.includes(k)?' on':'')+'">'+k+'<i></i></div>').join('')+'</div>':'';
   return '<p class="drug">'+esc(x.name)+'</p>'+when+'<div class="facts">'+
   '<div>한 번에<span>'+esc(x.dose)+'</span></div><div>하루<span>'+esc(x.times_per_day)+'번</span></div>'+
   '<div>언제<span>'+esc(x.timing)+'</span></div><div>기간<span>'+esc(x.days)+'일분</span></div></div>';}).join('');
  $('gt').textContent=d.guidance?d.guidance.text:'';$('gt').style.display=d.guidance?'block':'none';drawHandover(d);}}
function draw(){if(D&&D.state==='handover')drawHandover(D);}
function clock(){const t=new Date();$('clock').textContent=
 t.getHours().toString().padStart(2,'0')+':'+t.getMinutes().toString().padStart(2,'0');}
async function tick(){clock();try{const r=await fetch('/state.json',{cache:'no-store'});render(await r.json());}catch(e){draw();}}
clock();render(__INIT__);setInterval(tick,500);</script></body></html>"""
PAGE = (PAGE.replace("__CONFIRM_S__", str(CONFIRM_S)).replace("__ENVELOPE_S__", str(ENVELOPE_S))
        .replace("__PAGE_S__", str(PAGE_S)))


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
    marks = []
    if state == "idle" and reason == "reset":
        marks.append("이전 분 옷차림 자료 삭제 완료")
    else:
        marks.append("옷차림 사진은 전달 뒤 삭제")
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
