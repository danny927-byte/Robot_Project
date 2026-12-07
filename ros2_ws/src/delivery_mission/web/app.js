// 로봇 화면 동작. robot_screen_node가 /web/app.js로 내보낸다.
// INIT(첫 상태)과 TIMING(약 전달 장면 초)은 index.html에서 노드가 채운다.
const Q=new URLSearchParams(location.search),SOUND=Q.get('sound')==='1',TTS=Q.get('tts')==='1';
const SLOT=['아침','점심','저녁','자기 전'],CONFIRM=TIMING.confirm,ENVELOPE=TIMING.envelope,PAGE=TIMING.page;
const ICON={pharmacy:'<rect x="8" y="8" width="84" height="84" rx="10" fill="none" stroke="#fff" stroke-width="7"/><path d="M50 26v48M26 50h48" stroke="#fff" stroke-width="13"/>',
bag:'<path d="M22 30h56l-5 62H27z" fill="none" stroke="#fff" stroke-width="7" stroke-linejoin="round"/><path d="M36 30c0-14 28-14 28 0" fill="none" stroke="#fff" stroke-width="7"/><path d="M50 48v30M35 63h30" stroke="#fff" stroke-width="9"/>',
person:'<circle cx="50" cy="24" r="14" fill="#fff"/><path d="M24 94V62c0-14 12-22 26-22s26 8 26 22v32" fill="#fff"/>'};
let fails=0,lastRef='',lastState='',lastTone='',hv={key:'',t0:0,skip:0,answer:''},said='',D=null;
function esc(t){return String(t).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));}
function $(i){return document.getElementById(i);}
function now(){return Date.now()/1000;}
function beep(){if(!SOUND)return;try{const a=new (window.AudioContext||window.webkitAudioContext)(),o=a.createOscillator(),g=a.createGain();
 o.frequency.value=lastTone==='problem'?330:880;g.gain.setValueAtTime(.18,a.currentTime);g.gain.exponentialRampToValueAtTime(.001,a.currentTime+.35);
 o.connect(g);g.connect(a.destination);o.start();o.stop(a.currentTime+.36);}catch(e){}}
function say(t){if(!TTS||!t||t===said||!window.speechSynthesis)return;said=t;speechSynthesis.cancel();
 const u=new SpeechSynthesisUtterance(t);u.lang='ko-KR';u.rate=.9;
 // 서버 Firefox(speech-dispatcher + espeak-ng)는 한국어 목소리 lang이 'ko'라 lang만으로는 기본(영어) 목소리로 읽는다.
 const vs=speechSynthesis.getVoices().filter(v=>/^ko/i.test(v.lang));
 const v=vs.find(x=>/^korean$/i.test(x.name))||vs[0];if(v)u.voice=v;speechSynthesis.speak(u);}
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
  if(fail&&i===d.step)c+=' fail';else if(d.state==='done'&&i===n-1)c+=' cur';else if(i<d.step||d.state==='done')c+=' done';else if(i===d.step)c+=' cur';
  return '<div class="'+c+'"><i></i>'+esc(name)+'</div>';}).join('');
 const pos=d.state==='done'?(n-.5)/n*100:d.step<0?0:(d.step+.5)/n*100;
 $('bot').style.left=pos+'%';$('gone').style.width=(d.state==='done'?100:pos)+'%';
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
async function tick(){clock();try{const r=await fetch('/state.json',{cache:'no-store'});const d=await r.json();fails=0;render(d);}
 catch(e){fails++;draw();}document.body.classList.toggle('offline',fails>=3);}
clock();render(INIT);setInterval(tick,500);