"""Standalone browser replay of independently integrated numerical states."""
import json


def replay(cases):
    data = json.dumps(cases, allow_nan=False)
    return """<!doctype html><meta charset="utf-8"><title>Serial pendulum laboratory</title>
<style>
body{font:16px system-ui;margin:2rem;background:#111827;color:#e5e7eb}
#views{display:flex;flex-wrap:wrap;gap:1rem}section{flex:1;min-width:300px;max-width:720px;background:#1f2937;padding:1rem;border-radius:8px}
svg{width:100%;background:#0b1220;border-radius:5px}input{width:min(75vw,900px)}pre{white-space:pre-wrap}button{padding:.5rem 1rem}
</style><h1>Serial pendulum laboratory</h1><p>Independent nonlinear integration • synchronized playback</p>
<button id="play">Pause</button> <input id="time" type="range" min="0" step=".005" value="0"> <output id="clock"></output>
<div id="views"></div><script>const cases=""" + data + """;
const views=document.querySelector('#views'), slider=document.querySelector('#time');
const clock=document.querySelector('#clock'), btn=document.querySelector('#play');
const end=Math.max(...cases.map(c=>c.t.at(-1))); slider.max=end;
const colors=['#60a5fa','#34d399','#fbbf24'];
const panels=cases.map(c=>{
 const el=document.createElement('section'); views.append(el);
 el.innerHTML='<h2>'+c.base+'</h2><svg viewBox="0 0 640 380"></svg><p class="value"></p><svg class="chart" viewBox="0 0 640 150"></svg><pre></pre>';
 el.querySelector('pre').textContent=JSON.stringify(c.metrics,null,2);
 const chart=el.querySelector('.chart'), cap=Math.max(1,...c.u.map(Math.abs));
 const pts=c.u.map((u,i)=>[35+575*c.t[i]/end,75-58*u/cap].join(',')).join(' ');
 chart.innerHTML='<text x="12" y="15" fill="white">Actuator input ('+(c.base==='cart'?'N':'N·m')+')</text><path d="M35 75H610" stroke="#64748b"/><polyline points="'+pts+'" fill="none" stroke="#60a5fa"/><line class="cursor" y1="18" y2="140" stroke="#fbbf24"/>';
 return el;
});
function draw(t){
 clock.value=t.toFixed(2)+' s';
 cases.forEach((c,k)=>{
  let i=0;while(i+1<c.t.length&&c.t[i+1]<=t)i++;
  const j=Math.min(i+1,c.t.length-1), a=j===i?0:(t-c.t[i])/(c.t[j]-c.t[i]);
  const z=c.z[i].map((v,h)=>v+a*(c.z[j][h]-v));
  const cart=c.base==='cart', scale=95, x0=320+(cart?z[0]*scale:0);
  let x=x0,y=190;
  let s='<path d="M30 190H610" stroke="#64748b" stroke-dasharray="4 5"/>';
  if(cart)s+='<rect x="'+(x-15)+'" y="183" width="30" height="14" rx="3" fill="#94a3b8"/>';
  c.length.forEach((l,h)=>{
   const th=z[h+(cart?1:0)], X=x+scale*l*Math.sin(th),Y=y+scale*l*Math.cos(th);
   s+='<line x1="'+x+'" y1="'+y+'" x2="'+X+'" y2="'+Y+'" stroke="'+colors[h]+'" stroke-width="6" stroke-linecap="round"/><circle cx="'+x+'" cy="'+y+'" r="5" fill="white"/>';
   x=X;y=Y;
  });s+='<circle cx="'+x+'" cy="'+y+'" r="4" fill="white"/>';
  panels[k].querySelector('svg').innerHTML=s;
  panels[k].querySelector('.value').textContent='Input: '+c.u[i].toFixed(3)+(cart?' N':' N·m')+(cart?' | cart: '+z[0].toFixed(3)+' m':'');
  const cursor=panels[k].querySelector('.cursor');cursor.setAttribute('x1',35+575*t/end);cursor.setAttribute('x2',35+575*t/end);
 });
}
let playing=true, last=performance.now();
btn.onclick=()=>{playing=!playing;btn.textContent=playing?'Pause':'Play'};
slider.oninput=()=>{playing=false;btn.textContent='Play';draw(+slider.value)};
function tick(now){if(playing){slider.value=(+slider.value+(now-last)/1000)%(end+.005);draw(+slider.value)}last=now;requestAnimationFrame(tick)}
draw(0);requestAnimationFrame(tick);
</script>"""
