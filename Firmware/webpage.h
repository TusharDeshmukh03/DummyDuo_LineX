#pragma once
// Web terminal page for the line follower 
// Used for tunning parameters of bot, instead of reuploading the code via UART
const char PAGE[] PROGMEM = R"rawliteral(<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>LineBot</title>
<style>
:root{--bg:#101318;--card:#1a1e26;--fg:#e8eaed;--mut:#8a93a3;--line:#2a3040;--acc:#4da3ff}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.4 system-ui,sans-serif}
header{position:sticky;top:0;z-index:9;background:var(--card);border-bottom:1px solid var(--line);padding:8px;display:flex;flex-wrap:wrap;gap:6px;align-items:center}
button{background:#2b3140;color:var(--fg);border:0;border-radius:6px;padding:9px 12px;font:inherit}
button:active{filter:brightness(1.4)}
.go{background:#1e7d4a}.stop{background:#b03a3a}
main{display:grid;gap:10px;padding:10px;grid-template-columns:repeat(auto-fit,minmax(340px,1fr))}
section{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px}
.wide{grid-column:1/-1}
h3,h4{margin:0 0 8px;font-size:12px;color:var(--mut);text-transform:uppercase;letter-spacing:.06em}
h4{margin-top:14px;color:var(--acc)}
#bar{display:grid;grid-template-columns:repeat(16,1fr);gap:2px}
#bar div{text-align:center;font-size:10px;color:var(--mut)}
#bar i{display:block;height:28px;border-radius:4px;background:#e8eaed;border:1px solid var(--line)}
#bar i.b{background:#000}
.kv{display:grid;grid-template-columns:auto 1fr;gap:2px 10px;font-family:ui-monospace,Menlo,monospace;font-size:13px}
.kv span:nth-child(odd){color:var(--mut)}
#log{height:340px;overflow:auto;background:#0a0c10;border-radius:6px;padding:6px;font:12px/1.35 ui-monospace,Menlo,monospace;white-space:pre-wrap}
#log .k{color:#7cc4ff}#log .w{color:#ffb454}#log .e{color:#ff6b6b}#log .g{color:#3ddc84}
.row{display:flex;justify-content:space-between;align-items:center;gap:8px;padding:3px 0;border-bottom:1px solid #20252f}
.row input{width:96px;background:#0f1218;color:var(--fg);border:1px solid var(--line);border-radius:5px;padding:5px;font:inherit;text-align:right}
#cmd{width:100%;background:#0f1218;color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:9px;font:13px ui-monospace,monospace;margin-top:6px}
</style></head><body>
<header>
<b id=conn style="color:#ff5c5c">&#9679;</b><b>LineBot</b><span id=st>-</span>
<button class=go onclick="send('start')">START</button>
<button class=stop onclick="send('stop')">STOP</button>
<button onclick="send('suction on')">Suction ON</button>
<button onclick="send('suction off')">OFF</button>
<button onclick="send('cal')">Calibrate</button>
<button onclick="send('caldone')">Cal done</button>
<button onclick="send('calauto')">Auto cal</button>
<button onclick="send('mtest')">Motor test</button>
<button onclick="send('enc0')">Enc reset</button>
<button onclick="send('save');setTimeout(sync,500)">Save cfg</button>
<button onclick="send('defaults');setTimeout(sync,500)">Defaults</button>
</header>
<main>
<section><h3>Line sensors (sensor 0 = left)</h3><div id=bar></div>
<div class=kv style="margin-top:10px" id=tel></div></section>
<section class=wide><h3>Robot log</h3><div id=log></div>
<div style="margin-top:6px;display:flex;gap:8px;align-items:center">
<label><input type=checkbox id=pause> pause scroll</label>
<button onclick="log.innerHTML=''">Clear</button>
<button onclick="dl()">Download log</button></div>
<input id=cmd placeholder="command: help | set kp 40 | start | stop | ..." autocomplete=off></section>
<section class=wide><h3>Configuration (changes apply live; press Save cfg to keep)</h3><div id=cfg></div></section>
</main>
<script>
const $=id=>document.getElementById(id),log=$('log');let seq=0,logs=[];
const send=q=>fetch('/c?q='+encodeURIComponent(q)).catch(()=>{});
const bar=$('bar');for(let i=0;i<16;i++)bar.insertAdjacentHTML('beforeend','<div><i id=s'+i+'></i><span id=r'+i+'>0</span><br>'+i+'</div>');
function addLog(l){logs.push(l);const d=document.createElement('div');d.textContent=l;
 if(/FINISH/.test(l))d.className='g';else if(/FAIL|TIMEOUT|ABORT/.test(l))d.className='e';
 else if(/WARN|refused|unknown|LOST/.test(l))d.className='w';else if(/CROSS|RECOVER|launch/.test(l))d.className='k';
 const stick=log.scrollTop+log.clientHeight>=log.scrollHeight-40;log.appendChild(d);
 while(log.childElementCount>1500)log.removeChild(log.firstChild);
 if(stick&&!$('pause').checked)log.scrollTop=log.scrollHeight;}
function kv(el,a){el.innerHTML=a.map(x=>'<span>'+x[0]+'</span><span>'+x[1]+'</span>').join('')}
function upd(j){$('st').textContent=j.state;
 for(let i=0;i<16;i++){$('s'+i).className=j.mask[i]=='1'?'b':'';$('r'+i).textContent=j.raws[i];}
 kv($('tel'),[['line error',j.err],['motor L / R',j.l+' / '+j.r],['encoder L / R',j.el+' / '+j.er],
 ['distance mm',j.mm],['suction PWM',j.suc],['calibrated',j.cal?'yes':'NO'],['last event',j.dec],
 ['lost-line events',j.nl],['crossings',j.nx],['uptime s',(j.up/1000).toFixed(1)]]);}
async function poll(){try{const j=await (await fetch('/p?from='+seq)).json();seq=j.seq;j.log.forEach(addLog);upd(j);
 $('conn').style.color='#3ddc84'}catch(e){$('conn').style.color='#ff5c5c'}setTimeout(poll,150)}
async function sync(){try{const j=await (await fetch('/cfg')).json();const c=$('cfg');let g='';
 j.p.forEach(p=>{let i=document.getElementById('c_'+p.k);
  if(!i){if(p.g!==g){g=p.g;const h=document.createElement('h4');h.textContent=g;c.appendChild(h);}
   const r=document.createElement('label');r.className='row';const s=document.createElement('span');s.textContent=p.l+'  ['+p.k+']';
   i=document.createElement('input');i.id='c_'+p.k;i.onchange=()=>{send('set '+p.k+' '+i.value);setTimeout(sync,300)};
   r.appendChild(s);r.appendChild(i);c.appendChild(r);}
  if(document.activeElement!==i)i.value=p.v;});}catch(e){}}
$('cmd').onkeydown=e=>{if(e.key==='Enter'&&e.target.value){send(e.target.value);e.target.value='';}};
function dl(){const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([logs.join('\n')],{type:'text/plain'}));a.download='linebot_log.txt';a.click();}
poll();sync();
</script></body></html>)rawliteral";
