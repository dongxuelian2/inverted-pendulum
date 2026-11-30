"use strict";

const form=document.querySelector("#controls");
const range=document.querySelector("#time");
const status=document.querySelector("#status");
const toggle=document.querySelector("#toggle");
const view=document.querySelector("#world").getContext("2d");
const colors=["#80e7db","#f6bb83"];
let data,run,frame=0,epoch,revision=0,screenTimes,plotRows;
let playing=!matchMedia("(prefers-reduced-motion: reduce)").matches;

function stroke(ctx,points,tint,width=1) {
  ctx.beginPath();
  points.forEach(([x,y],j)=>j?ctx.lineTo(x,y):ctx.moveTo(x,y));
  ctx.strokeStyle=tint;
  ctx.lineWidth=width;
  ctx.lineCap="round";
  ctx.stroke();
}

function accept(result) {
  run=result;
  frame=0;
  epoch=undefined;
  range.max=run.t.length-1;
  screenTimes=run.t.map(t=>t+5*run.events.reduce((sum,ev)=>sum+Math.max(0,Math.min(.12,t-ev.time+.04)),0));
  plotRows={f:run.f.map(x=>[x]),r:run.r,e:run.e.map((x,i)=>[x,run.loss[i]])};
}

function preset() {
  revision++;
  const name=form.elements.case.value;
  form.elements.left.value=name==="wedge"?"-.52":"-.40";
  form.elements.right.value=name==="wedge"?".37":".27";
  form.elements.friction.value=".10";
  form.elements.restitution.value="0";
  form.elements.kick.value=name==="recover"?".30":"0";
  form.elements.kickTime.value=".64";
  form.elements.feedback.checked=true;
  status.textContent="Computed reference trajectory";
  accept(data[name]);
}

function arrow(m,x,y,tint) {
  const origin=m(x),end=m(y);
  const [a,b]=end;
  const length=Math.hypot(end[0]-origin[0],end[1]-origin[1]);
  if (length<3) return;
  const u=(a-origin[0])/length,v=(b-origin[1])/length;
  stroke(view,[origin,end,[a-9*u+4*v,b-9*v-4*u]],tint,2.8);
  stroke(view,[end,[a-9*u-4*v,b-9*v+4*u]],tint,2.8);
}

function world(i) {
  view.clearRect(0,0,1040,370);
  const m=([x,y])=>[520+x*292,185-y*290];
  try {
    view.save();
    view.beginPath();view.rect(35,22,970,326);view.clip();
    for (let x=-1.6;x<1.7;x+=.1) stroke(view,[m([x,-.57]),m([x,.57])],"#25394f");
    stroke(view,[m([-1.6,0]),m([1.6,0])],"#526987",2);
    run.walls.forEach(([n,b],j)=>{
      const center=n.map(x=>b*x), tang=[-n[1],n[0]];
      const at=s=>m(center.map((x,k)=>x+s*tang[k]));
      stroke(view,[at(-1.9),at(1.9)],run.mode[i]===j?"#f6bb83":"#849bb8",run.mode[i]===j?4:2);
    });
    const pivot=[run.x[i],0], tip=run.p[i];
    stroke(view,[m(pivot),m(tip)],"#80e7db",5.5);
    const [px,py]=m(pivot);
    view.fillStyle="#89a5c1";view.beginPath();view.roundRect(px-18,py-8,36,19,4);view.fill();
    const [x,y]=m(tip);
    view.fillStyle="#f6bb83";view.beginPath();view.arc(x,y,6,0,2*Math.PI);view.fill();
    arrow(m,[pivot[0],.06],[pivot[0]+run.f[i]*.015,.06],"#cf9cf2");
    const hit=run.events.find(a=>Math.abs(a.time-run.t[i])<.042);
    if(hit){
      const [n]=run.walls[hit.surface], tang=[-n[1],n[0]];
      const arrowEnd=hit.point.map((p,j)=>p+Math.min(.19,.075+hit.normal_impulse)*n[j]
                                             +hit.tangent_impulse*.25*tang[j]);
      arrow(m,hit.point,arrowEnd,"#ffd195");
    }
    if(run.mode[i]>=0){
      const [n]=run.walls[run.mode[i]];
      arrow(m,tip,tip.map((x,j)=>x+.035*run.r[i][0]*n[j]),"#f6bb83");
    }
  } finally { view.restore(); }
  const stat=run.metrics;
  const mode=run.mode[i]>=0?run.walls[run.mode[i]][2]+" · sliding support":"Free motion";
  document.querySelector("#metrics").textContent=
    `${mode} · ${stat.absolute_work_j.toFixed(2)} J work · ${run.loss[i].toFixed(4)} J cumulative impact loss`;
}

function chart(id,i) {
  const canvas=document.getElementById(id), c=canvas.getContext("2d");
  const rows=plotRows[id], flat=rows.flat();
  const lo=Math.min(-.0001,...flat),hi=Math.max(.0001,...flat);
  const x=t=>45+(canvas.width-53)*t/run.t.at(-1);
  const y=v=>canvas.height-18-(canvas.height-35)*(v-lo)/(hi-lo);
  c.clearRect(0,0,canvas.width,canvas.height);
  c.fillStyle="#a9bfd7";c.font="11px ui-monospace, monospace";
  for(const v of [lo,(lo+hi)/2,hi]){
    stroke(c,[[x(0),y(v)],[x(run.t.at(-1)),y(v)]],"#344760");
    c.fillText(v.toPrecision(2),2,y(v)+4);
  }
  rows[0].forEach((_,k)=>stroke(c,rows.map((r,j)=>[x(run.t[j]),y(r[k])]),colors[k],1.45));
  run.events.forEach(a=>stroke(c,[[x(a.time),12],[x(a.time),canvas.height-12]],"#c48457"));
  stroke(c,[[x(run.t[i]),10],[x(run.t[i]),canvas.height-10]],"#eaf2fb");
}

function update(t){
  if(playing){
    if(epoch===undefined)epoch=t-screenTimes[frame]*1000;
    const display=(t-epoch)/1000%screenTimes.at(-1);
    frame=Math.max(0,screenTimes.findLastIndex(x=>x<=display));
  }
  if(frame!==update.frame||run!==update.run){
    world(frame);
    ["f","r","e"].forEach(key=>chart(key,frame));
    range.value=frame;
    document.querySelector("#clock").textContent=`${run.t[frame].toFixed(2)} s`;
    update.frame=frame;update.run=run;
  }
  requestAnimationFrame(update);
}

function play(value){playing=value;epoch=undefined;toggle.textContent=playing?"Pause":"Play";}
toggle.onclick=()=>play(!playing);
range.oninput=()=>{frame=Number(range.value);play(false);};
form.elements.case.onchange=preset;
form.onsubmit=async event=>{
  event.preventDefault();
  const request=++revision,button=form.querySelector("button");
  button.disabled=true;
  status.textContent=form.elements.replan.checked?"Solving contact complementarity and verifying modes…":"Integrating the event-driven plant…";
  try {
    const values=Object.fromEntries(new FormData(form));
    if(values.case==="recover")values.case="exploit";
    const response=await fetch("/simulate",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify(values)});
    if(!response.ok)throw new Error("No verified trajectory for the requested settings.");
    const result=await response.json();
    if(request===revision){
      accept(result);
      const m=result.metrics;
      status.textContent=m.minimum_tip_gap_m<-.000002||m.cart_left_m<Number(values.left)||
        m.cart_right_m>Number(values.right)||m.peak_impulse_ns>.90||m.peak_reaction_n>36||
        m.peak_cart_speed_m_s>2.9 ? "Replayed trajectory exceeds a mechanical budget." : "Recomputed trajectory";
    }
  }catch(error){
    if(request===revision)status.textContent=location.protocol==="file:"?
      "Start the local server to recompute the physical trajectory.":error.message;
  }finally{button.disabled=false;}
};

async function initialize(){
  const bytes=Uint8Array.from(atob(window.CONTACT),c=>c.charCodeAt(0));
  const decoded=new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  data=await new Response(decoded).json();
  preset();
  play(playing);
  requestAnimationFrame(update);
}
initialize().catch(error=>{status.textContent=error.message;});
