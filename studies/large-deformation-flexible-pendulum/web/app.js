"use strict";

const form = document.querySelector("#controls");
const slider = document.querySelector("#time");
const status = document.querySelector("#status");
const toggle = document.querySelector("#toggle");
const world = document.getElementById("world").getContext("2d");
const hues = ["#7ce1e1", "#fec77f", "#9baaf9", "#f28bae", "#98d18a", "#d6b9ef"];
let presets, run, tick = 0, startTime, revision = 0;
let playing = !matchMedia("(prefers-reduced-motion: reduce)").matches;

function polyline(ctx, points, color, width = 1) {
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineCap = "round";
  ctx.beginPath();
  points.forEach(([x,y],i) => i ? ctx.lineTo(x,y) : ctx.moveTo(x,y));
  ctx.stroke();
}

function accept(next) {
  run = next;
  slider.max = run.t.length - 1;
  tick = 0;
  startTime = undefined;
  const items = [
    ["Work", run.metrics.absolute_cart_work_j, "J"],
    ["Peak curvature", run.metrics.peak_curvature_per_m, "m⁻¹"],
    ["Peak power", run.metrics.peak_power_w, "W"],
    ["Final angle", run.metrics.final_rigid_angle_deg, "°"],
  ];
  document.querySelector("#metrics").replaceChildren(...items.map(([label,value,unit]) => {
    const span = document.createElement("span");
    const strong = document.createElement("strong");
    strong.textContent = `${value.toFixed(2)} ${unit}`;
    span.append(`${label} `, strong);
    return span;
  }));
}

function preset() {
  revision++;
  const name = form.elements.case.value;
  form.elements.stiffness.value = name === "stiffer" ? ".32" : ".18";
  form.elements.kick.value = "0";
  form.elements.feedback.checked = true;
  status.textContent = "Computed reference trajectory";
  accept(presets[name]);
}

function draw(t) {
  const {width, height} = world.canvas;
  world.clearRect(0,0,width,height);
  const map = ([x,y]) => [width/2+235*x, height/2-228*y];
  for (let x = -2; x <= 2; x += .2) {
    const pixel = map([x,0])[0];
    polyline(world, [[pixel,26],[pixel,height-21]], "#21374e");
  }
  polyline(world, [map([-1.2,0]), map([1.2,0])], "#59728d", 3);
  const points = run.p[t].map(map);
  const [x,y] = points[0];
  world.fillStyle = "#849ebd";
  world.beginPath();
  world.roundRect(x-27,y-7,54,19,5);
  world.fill();
  if (t > 0) polyline(world, run.p.slice(0,t+1).map(row => map(row.at(-1))), "#637c99", 1.5);
  for (let i=1; i<points.length; i++) {
    const k = (run.k[t][i-1]+run.k[t][i])/2;
    const saturation = Math.min(1, Math.abs(k)/3.3);
    const color = k >= 0 ? `hsl(28 93% ${65+20*(1-saturation)}%)`
      : `hsl(188 83% ${59+25*(1-saturation)}%)`;
    polyline(world, points.slice(i-1,i+1),color,7);
  }
  const force = run.f[t];
  const end = x+4*force;
  if (Math.abs(force) > .15) {
    polyline(world, [[x,y+38],[end,y+38]], "#fec77f", 2);
    polyline(world, [[end-7*Math.sign(force),y+33],[end,y+38],[end-7*Math.sign(force),y+43]], "#fec77f", 2);
  }
  world.font = "14px system-ui";
  world.fillStyle = "#a9bfd7";
  world.fillText("Negative curvature",26,31);
  world.fillText("Positive curvature",width-154,31);
}

function plot(id, rows, marker, limits) {
  const c = document.getElementById(id);
  const ctx = c.getContext("2d");
  const {width:w,height:h} = c;
  ctx.clearRect(0,0,w,h);
  if (!rows[0].length) {
    ctx.fillStyle = "#a9bfd7";
    ctx.font = "14px system-ui";
    ctx.fillText("Rigid constraint",28,h/2);
    return;
  }
  const flat = rows.flat();
  const [lo,hi] = limits || [Math.min(-.001,...flat),Math.max(.001,...flat)];
  const x = i => 46+i*(w-57)/(rows.length-1);
  const y = n => h-18-(n-lo)*(h-37)/(hi-lo);
  ctx.font = "12px ui-monospace,monospace";
  ctx.fillStyle = "#a9bfd7";
  [lo,(lo+hi)/2,hi].forEach(value => {
    polyline(ctx,[[x(0),y(value)],[x(rows.length-1),y(value)]],"#324861");
    ctx.fillText(value.toPrecision(2),3,y(value)+4);
  });
  rows[0].forEach((_,j) => polyline(ctx,rows.map((row,i) => [x(i),y(row[j])]),hues[j%hues.length],1.4));
  if (marker !== null) polyline(ctx,[[x(marker),10],[x(marker),h-10]],"#e8effb");
}

function update(t) {
  if (playing) {
    if (startTime === undefined) startTime = t-1000*run.t[tick];
    const time = (t-startTime)/1000 % run.t.at(-1);
    tick = Math.max(0,run.t.findLastIndex(x => x<=time));
  }
  if (tick !== update.tick || run !== update.run) {
    draw(tick);
    plot("energy",run.e,tick);
    plot("modes",run.b,tick);
    plot("strain",run.k[tick].map(k=>[100*run.radius*k]),null,[-2,2]);
    plot("density",run.k[tick].map(k=>[run.stiffness*k*k/2]),null,
      [0, Math.max(.002,run.stiffness*run.metrics.peak_curvature_per_m**2/2)]);
    slider.value = tick;
    document.querySelector("#clock").textContent = `${run.t[tick].toFixed(2)} s`;
    update.tick = tick;
    update.run = run;
  }
  requestAnimationFrame(update);
}

function setPlaying(value) {
  playing = value;
  startTime = undefined;
  toggle.textContent = playing ? "Pause" : "Play";
}

toggle.onclick = () => setPlaying(!playing);
slider.oninput = () => {
  tick = Number(slider.value);
  setPlaying(false);
};
form.elements.case.onchange = preset;
form.onsubmit = async event => {
  event.preventDefault();
  const token = ++revision;
  const body = Object.fromEntries(new FormData(form));
  const button = form.querySelector("button");
  button.disabled = true;
  status.textContent = body.replan ? "Running constrained trajectory optimization…" : "Integrating nonlinear beam…";
  try {
    const response = await fetch("/simulate",{
      method:"POST", headers:{"Content-Type":"application/json"},body:JSON.stringify(body),
    });
    if (!response.ok) throw new Error(response.status === 400 ? "The requested solve failed." : "Start the local server to solve custom scenarios.");
    const calculated = await response.json();
    if (token === revision) {
      accept(calculated);
      status.textContent = "Recomputed trajectory";
    }
  } catch (error) {
    if (token === revision) status.textContent = location.protocol === "file:" ? "Start the local server to solve custom scenarios." : error.message;
  } finally {
    button.disabled = false;
  }
};

async function init() {
  const bytes = Uint8Array.from(atob(window.BEAM),c=>c.charCodeAt(0));
  const content = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  presets = await new Response(content).json();
  preset();
  setPlaying(playing);
  requestAnimationFrame(update);
}
init().catch(error=>{status.textContent = error.message;});
