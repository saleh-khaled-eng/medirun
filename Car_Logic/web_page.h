// Dashboard page served at http://192.168.4.1 . It asks /status for JSON every 500 ms.
#pragma once
const char WEB_PAGE[] = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Hospital Car</title>
<style>
body{font-family:sans-serif;margin:12px;background:#eef1f4;color:#222}
h1{font-size:20px;margin:4px 0 10px}h3{margin:14px 0 6px}
.g{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:8px}
.c{background:#fff;border-radius:8px;padding:8px}.k{font-size:12px;color:#666}.v{font-size:18px;font-weight:bold}
.bar{height:12px;background:#ddd;border-radius:4px;margin:2px 0 6px}.bar div{height:100%;background:#2a7;border-radius:4px}
#log{font-family:monospace;font-size:12px;white-space:pre;background:#111;color:#ddd;padding:8px;border-radius:8px;max-height:320px;overflow:auto}
button{font-size:15px;padding:8px 12px;margin:2px;border-radius:6px;border:1px solid #888;background:#fff}
#conn{font-size:13px;margin-left:8px}
</style></head><body>
<h1>Hospital Delivery Car <span id="conn"></span></h1>
<div><button onclick="c('start')">0 Start</button><button onclick="c('1')">1 Circle</button>
<button onclick="c('2')">2 Square</button><button onclick="c('3')">3 Triangle</button>
<button onclick="c('home')">POWER</button></div>
<h3>Car</h3><div class="g" id="f"></div>
<h3>Model</h3><div class="c" id="ai"></div>
<h3>Log</h3><div id="log"></div>
<script>
const F=[['state','State'],['target','Target'],['line','Line L M R'],['cm','Distance cm'],['servo','Servo angle'],
['model','Model'],['dir','Direction'],['button','Last button'],['led','LEDs'],['heap','Free RAM']];
function c(b){fetch('/cmd?b='+b)}
const $=id=>document.getElementById(id);
async function u(){
 try{
  const s=await (await fetch('/status')).json();
  $('f').innerHTML=F.map(x=>'<div class="c"><div class="k">'+x[1]+'</div><div class="v">'+s[x[0]]+'</div></div>').join('');
  let h='';
  for(const k in s.scores){const p=Math.round(s.scores[k]*100);h+=k+' '+p+'%<div class="bar"><div style="width:'+p+'%"></div></div>';}
  h+='<div class="k">time '+s.ai_ms+' ms &nbsp; decision: <b>'+s.decision+'</b></div>';
  $('ai').innerHTML=h;
  const L=$('log'),end=L.scrollTop+L.clientHeight>=L.scrollHeight-4;
  L.textContent=s.log.join('\n'); if(end)L.scrollTop=L.scrollHeight;
  $('conn').textContent='(connected)';
 }catch(e){$('conn').textContent='(no connection)';}
 setTimeout(u,500);
}
u();
</script></body></html>)HTML";
