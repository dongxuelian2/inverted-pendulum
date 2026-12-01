"use strict";

const form=document.querySelector("#controls");
const view=document.getElementById("world").getContext("2d");
const range=document.getElementById("time");
const status=document.getElementById("status");
const toggle=document.getElementById("toggle");
const palette=["#82e7df","#ffbc83"];
let presets,run,charts,frame=0,epoch,revision=0;
let playing=!matchMedia("(prefers-reduced-motion: reduce)").matches;

function line(ctx,points,color,width=1) {
  ctx.beginPath();
  points.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.lineCap="round";ctx.stroke();
}

function accept(next) {
  run=next;
  frame=0;
  range.max=run.t.length-1;
  epoch=undefined;
  charts={e:run.e,flux:run.flux,p:run.p.map(p=>[p]),f:run.f.map(f=>[f])};
  const m=run.metrics;
  document.getElementById("metrics").textContent="frequencies_hz" in m
    ? `Natural frequencies ${m.frequencies_hz.map(x=>x.toFixed(3)).join(" / ")} Hz · final-cycle excitation ${m.final_cycle_mean_excitation_j.map(x=>x.toFixed(4)).join(" / ")} J`
    : `Swing work ${m.swing_work_j.toFixed(2)} J · phase RMS ${m.rms_phase_gap_deg.toFixed(1)}° · final error ${m.final_angle_deg.toFixed(2)}°`;
}

function preset() {
  revision++;
  const name=form.elements.case.value;
  form.elements.namedItem("length").value=(presets[name].lengths[1]/presets[name].lengths[0]).toPrecision(7);
  form.elements.mass.value=(.17/.19).toPrecision(7);
  form.elements.inertia.value="1";
  form.elements.kick.value=name==="kick"?".39":"0";
  status.textContent="Computed reference trajectory";
  accept(presets[name]);
}

function render(i) {
  const {width,height}=view.canvas;
  const zoom=Math.min(258,190/Math.max(...run.lengths));
  const x=width/2+zoom*run.x[i];
  const z=height/2;
  view.clearRect(0,0,width,height);
  for(let u=-1.85;u<=1.9;u+=.15){
    const mark=width/2+zoom*u;
    line(view,[[mark,25],[mark,height-27]],"#24394f");
  }
  line(view,[[width/2-1.13*zoom,z],[width/2+1.13*zoom,z]],"#5f7895",2.5);
  view.fillStyle="#8ca8c6";
  view.beginPath();view.roundRect(x-34,z-9,68,21,5);view.fill();
  run.lengths.forEach((length,j)=>{
    const px=x+(j?15:-15),q=run.q[i][j];
    const tip=[px+zoom*length*Math.sin(q),z-zoom*length*Math.cos(q)];
    line(view,[[px,z],tip],palette[j],5);
    view.fillStyle=palette[j];
    view.beginPath();view.arc(...tip,6,0,2*Math.PI);view.fill();
  });
  const f=run.f[i];
  if(Math.abs(f)>.05){
    const end=x+f*4.5;
    line(view,[[x,z+36],[end,z+36]],"#c79af2",2.5);
    line(view,[[end-7*Math.sign(f),z+31],[end,z+36],[end-7*Math.sign(f),z+41]],"#c79af2",2.5);
  }
  view.font="15px system-ui";
  run.lengths.forEach((length,j)=>{
    view.fillStyle=palette[j];
    view.fillText(`${j?"Rod 2":"Rod 1"} · ${length.toFixed(2)} m`,35,32+23*j);
  });
}

function plot(id,i) {
  const canvas=document.getElementById(id),ctx=canvas.getContext("2d");
  const values=charts[id].flat();
  const low=Math.min(-.001,...values),high=Math.max(.001,...values);
  const x=j=>45+(canvas.width-53)*run.t[j]/run.t.at(-1);
  const y=v=>canvas.height-18-(v-low)*(canvas.height-34)/(high-low);
  ctx.clearRect(0,0,canvas.width,canvas.height);
  ctx.font="11px ui-monospace,monospace";
  ctx.fillStyle="#a9bfd7";
  for(const v of [low,(high+low)/2,high]){
    line(ctx,[[45,y(v)],[canvas.width-8,y(v)]],"#354a64");
    ctx.fillText(v.toPrecision(2),3,y(v)+4);
  }
  charts[id][0].forEach((_,k)=>line(ctx,charts[id].map((row,j)=>[x(j),y(row[k])]),palette[k],1.4));
  line(ctx,[[x(i),10],[x(i),canvas.height-10]],"#e8effa");
}

function step(now) {
  if(playing){
    if(epoch===undefined)epoch=now-1000*run.t[frame];
    const t=(now-epoch)/1000%run.t.at(-1);
    frame=Math.max(0,run.t.findLastIndex(x=>x<=t));
  }
  if(frame!==step.frame||run!==step.run){
    render(frame);
    Object.keys(charts).forEach(id=>plot(id,frame));
    range.value=frame;
    document.getElementById("clock").textContent=`${run.t[frame].toFixed(2)} s`;
    step.frame=frame;step.run=run;
  }
  requestAnimationFrame(step);
}

function play(value){playing=value;epoch=undefined;toggle.textContent=playing?"Pause":"Play";}
range.oninput=()=>{frame=Number(range.value);play(false);};
toggle.onclick=()=>play(!playing);
form.elements.case.onchange=preset;
form.onsubmit=async event=>{
  event.preventDefault();
  const token=++revision,button=form.querySelector("button");
  button.disabled=true;
  status.textContent=form.elements.replan.checked?"Optimizing the shared cart drive…":"Integrating both passive rods…";
  try{
    const response=await fetch("/simulate",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify(Object.fromEntries(new FormData(form)))});
    if(!response.ok)throw new Error("The requested trajectory or gain could not be solved.");
    const result=await response.json();
    if(token===revision){
      accept(result);
      const m=result.metrics;
      status.textContent=m.peak_cart_travel_m>1.13||m.peak_cart_speed_m_s>3.25
        ?"The replay exceeds a workspace or speed budget.":"Recomputed trajectory";
    }
  }catch(error){
    if(token===revision)status.textContent=location.protocol==="file:"?
      "Start the local server to compute a new trajectory.":error.message;
  }finally{button.disabled=false;}
};
async function init(){
  const bytes=Uint8Array.from(atob(window.PARALLEL),c=>c.charCodeAt(0));
  const decoded=new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  presets=await new Response(decoded).json();
  preset();play(playing);requestAnimationFrame(step);
}
init().catch(error=>{status.textContent=error.message;});
