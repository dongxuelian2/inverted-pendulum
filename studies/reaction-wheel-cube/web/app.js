"use strict";

const form = document.getElementById("controls");
const status = document.getElementById("status");
const range = document.getElementById("time");
const toggle = document.getElementById("toggle");
const canvas = document.getElementById("world");
let scene, presets, run, frame = 0, epoch, redraw = true, revision = 0;
let playing = !matchMedia("(prefers-reduced-motion: reduce)").matches;
const names = ["Face support","Edge support","Vertex support","Free flight","Vertex impact"];
const tracks = ["w","h","e"];
const colors = ["#59ecdc","#fdaf63","#a0a8ff"];

function drawPlot(channel,index) {
  const c = document.getElementById(channel);
  const ctx = c.getContext("2d");
  const values = run[channel].flat();
  const lo = Math.min(-.00001,...values),hi = Math.max(.00001,...values);
  const x = i => 47+(c.width-57)*run.t[i]/run.t.at(-1);
  const y = v => c.height-16-(c.height-32)*(v-lo)/(hi-lo);
  function paint(coords,tint,width=1) {
    ctx.beginPath();
    coords.forEach(([a,b],i)=>i?ctx.lineTo(a,b):ctx.moveTo(a,b));
    ctx.strokeStyle=tint; ctx.lineWidth=width; ctx.stroke();
  }
  ctx.clearRect(0,0,c.width,c.height);
  ctx.font="11px ui-monospace, monospace";
  ctx.fillStyle="#a9bfd7";
  for (const v of [lo,(lo+hi)/2,hi]) {
    paint([[x(0),y(v)],[c.width-9,y(v)]],"#324861");
    ctx.fillText(v.toPrecision(2),3,y(v)+4);
  }
  colors.forEach((tint,j)=>paint(run[channel].map((v,i)=>[x(i),y(v[j])]),tint,1.35));
  paint([[x(index),11],[x(index),c.height-11]],"#eff6ff");
}

function select(data) {
  run = data;
  frame = 0;
  epoch = undefined;
  range.max = run.t.length-1;
  redraw = true;
}

function preset() {
  revision++;
  form.elements.tilted.checked = form.elements.case.value==="tilted";
  status.textContent = "Computed reference trajectory";
  select(presets[form.elements.case.value]);
}

function play(value) {
  playing = value;
  epoch = undefined;
  toggle.textContent = playing ? "Pause" : "Play";
}

function tick(time) {
  if (playing) {
    const speed = run.impulse ? .2 : 1;
    if (epoch === undefined) epoch = time - run.t[frame]*1000/speed;
    const now = (time-epoch)*speed/1000%run.t.at(-1);
    const next = Math.max(0,run.t.findLastIndex(t=>t<=now));
    redraw ||= next!==frame;
    frame = next;
  }
  if (redraw) {
    scene.draw(run,frame);
    tracks.forEach(key=>drawPlot(key,frame));
    document.getElementById("mode").textContent = names[run.m[frame]];
    document.getElementById("load").textContent = run.impulse
      ? `Energy loss ${run.metrics.impact_energy_loss_j.toFixed(3)} J · 0.2× playback`
      : `Ground load ${run.f[frame].toFixed(2)} N · friction reserve ${run.margin[frame].toFixed(2)} N`;
    document.getElementById("clock").textContent = `${run.t[frame].toFixed(2)} s`;
    range.value = frame;
    redraw = false;
  }
  requestAnimationFrame(tick);
}

form.elements.case.onchange=preset;
toggle.onclick=()=>play(!playing);
range.oninput=()=>{frame=Number(range.value);play(false);redraw=true;};
canvas.onpointerdown=event=>{canvas.setPointerCapture(event.pointerId);};
canvas.onpointermove=event=>{
  if (!canvas.hasPointerCapture(event.pointerId)) return;
  scene.orbit(-event.movementX*.008,event.movementY*.008);
  redraw=true;
};
canvas.onkeydown=event=>{
  const shifts={ArrowLeft:[-.12,0],ArrowRight:[.12,0],ArrowUp:[0,.12],ArrowDown:[0,-.12]};
  if (shifts[event.key]) { event.preventDefault();scene.orbit(...shifts[event.key]);redraw=true; }
};
form.onsubmit=async event=>{
  event.preventDefault();
  const token=++revision;
  const button=form.querySelector("button");
  button.disabled=true;
  status.textContent="Integrating ground-contact dynamics…";
  try {
    const response=await fetch("/simulate",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify(Object.fromEntries(new FormData(form)))});
    if (!response.ok) throw new Error("The solver could not integrate that scenario.");
    const result=await response.json();
    if (token===revision) {
      select(result);
      status.textContent = result.metrics.minimum_friction_margin_n<0 || result.metrics.minimum_vertex_gap_m<-.0001
        ? "A unilateral contact constraint failed for this setup." : "Recomputed trajectory";
    }
  } catch (error) {
    if (token===revision) status.textContent=location.protocol==="file:"?"Start the local server to simulate custom scenarios.":error.message;
  } finally { button.disabled=false; }
};
async function init() {
  scene=new CubeScene(canvas);
  const bytes=Uint8Array.from(atob(window.CUBE),c=>c.charCodeAt(0));
  const packed=new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  presets=await new Response(packed).json();
  preset();
  play(playing);
  requestAnimationFrame(tick);
}
init().catch(error=>{status.textContent=error.message;});
