"use strict";

let data;
const form = document.querySelector("#controls");
const scenario = document.querySelector("#scenario");
const waveform = document.querySelector("#waveform");
const world = document.querySelector("#world").getContext("2d");
const timeline = document.querySelector("#time");
const toggle = document.querySelector("#toggle");
const status = document.querySelector("#status");
const colors = ["#7ce1e1", "#fbc07e", "#9baaf9"];
const plots = [
  ["angle", (run, i) => Math.max(...run.angles[i].map(x => Math.abs(Math.atan2(Math.sin(x), Math.cos(x))) * 180 / Math.PI))],
  ["energy", (run, i) => run.energy[i]],
  ["power", (run, i) => run.power[i][0]],
];
let runs, series, animationStart, frame = 0, revision = 0;
let playing = !window.matchMedia("(prefers-reduced-motion: reduce)").matches;

function reset(next) {
  runs = next;
  timeline.max = runs[0].time.length - 1;
  frame = 0;
  animationStart = undefined;
  series = plots.map(([, pick]) => runs.map(run => run.time.map((_, i) => pick(run, i))));
}

function loadPreset() {
  revision++;
  const name = scenario.value;
  const wave = name === "unstable" ? "unstable" : waveform.value;
  const setup = data.waveforms[wave];
  form.elements.frequency.value = setup.frequency.toFixed(5);
  form.elements.amplitude.value = (setup.amplitude * 1000).toFixed(5);
  form.elements.harmonic.value = (setup.harmonic * 1000).toFixed(5);
  form.elements.angle.value = data.defaults.angle;
  form.elements.kick.value = data.defaults.kick;
  waveform.disabled = name === "unstable";
  status.textContent = "Computed reference trajectories";
  reset([1, 2, 3].map(n => data.runs[`${wave}-${n}-${name}`]));
}

function stroke(ctx, xy, color, width = 1) {
  ctx.beginPath();
  xy.forEach(([x, y], i) => i ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke();
}

function drawWorld(index) {
  world.clearRect(0, 0, 1000, 360);
  for (const [n, run] of runs.entries()) {
    const cx = 170 + 330 * n;
    const at = ([x, y]) => [cx + 176 * x, 185 - 176 * y];
    const points = run.points[index].map(at);
    world.save();
    world.beginPath();
    world.rect(cx-159, 26, 318, 300);
    world.clip();
    world.setLineDash([5, 7]);
    stroke(world, [[cx, 39], [cx, 321]], "#526783");
    world.setLineDash([]);
    stroke(world, [[cx - 33, points[0][1]], [cx + 33, points[0][1]]], "#829dbb", 4);
    world.lineJoin = "round";
    stroke(world, points, colors[n], 6);
    points.forEach(([x, y], i) => {
      world.beginPath();
      world.arc(x, y, i ? 6 : 8, 0, Math.PI * 2);
      world.fillStyle = colors[n];
      world.fill();
    });
    world.restore();
    world.fillStyle = colors[n];
    world.font = "600 18px system-ui";
    world.fillText(`${n + 1} ${n === 0 ? "link" : "links"}`, cx - 144, 35);
    if (n > 0) stroke(world, [[cx - 165, 24], [cx - 165, 325]], "#324861");
  }
}

function drawPlot(id, values, index) {
  const canvas = document.getElementById(id);
  const ctx = canvas.getContext("2d");
  const {width, height} = canvas;
  const low = Math.min(...values.flat()), high = Math.max(...values.flat());
  const x = i => 47 + i * (width - 57) / (values[0].length - 1);
  const y = value => height - 22 - (value - low) * (height - 44) / Math.max(1e-8, high - low);
  ctx.clearRect(0, 0, width, height);
  ctx.font = "12px ui-monospace, monospace";
  ctx.fillStyle = "#a9bfd7";
  for (const fraction of [0, .5, 1]) {
    const value = low + (high - low) * fraction;
    stroke(ctx, [[47, y(value)], [width - 9, y(value)]], "#324861");
    ctx.fillText(value.toPrecision(2), 2, y(value) + 4);
  }
  values.forEach((value, n) => stroke(ctx, value.map((v, i) => [x(i), y(v)]), colors[n], 1.35));
  stroke(ctx, [[x(index), 14], [x(index), height - 12]], "#edf6fe");
}

function refresh(timestamp) {
  if (playing) {
    if (animationStart === undefined) animationStart = timestamp - runs[0].time[frame] * 1000;
    const duration = runs[0].time.at(-1);
    frame = Math.floor((timestamp - animationStart) / 1000 % duration / duration * Number(timeline.max));
  }
  if (frame !== refresh.previous || runs !== refresh.runs) {
    drawWorld(frame);
    plots.forEach(([id], i) => drawPlot(id, series[i], frame));
    timeline.value = frame;
    document.querySelector("#clock").textContent = `${runs[0].time[frame].toFixed(2)} s`;
    refresh.previous = frame;
    refresh.runs = runs;
  }
  requestAnimationFrame(refresh);
}

toggle.addEventListener("click", () => {
  playing = !playing;
  animationStart = undefined;
  toggle.textContent = playing ? "Pause" : "Play";
});
timeline.addEventListener("input", () => {
  frame = Number(timeline.value);
  animationStart = undefined;
  playing = false;
  toggle.textContent = "Play";
});
scenario.addEventListener("change", loadPreset);
waveform.addEventListener("change", loadPreset);
form.addEventListener("submit", async event => {
  event.preventDefault();
  const token = ++revision;
  const parameters = Object.fromEntries(new FormData(form));
  parameters.amplitude /= 1000;
  parameters.harmonic /= 1000;
  const button = form.querySelector("button");
  button.disabled = true;
  status.textContent = "Integrating three nonlinear models…";
  try {
    const calculated = await Promise.all([1, 2, 3].map(async links => {
      const response = await fetch("/simulate", {
        method: "POST", headers: {"Content-Type": "application/json"},
        body: JSON.stringify({...parameters, links}),
      });
      if (!response.ok) throw new Error("Simulation endpoint unavailable");
      return response.json();
    }));
    if (token === revision) {
      reset(calculated);
      status.textContent = "Recomputed for the selected parameters";
    }
  } catch {
    if (token === revision) status.textContent = "Start the local lab server to recompute custom parameters.";
  } finally {
    button.disabled = false;
  }
});
toggle.textContent = playing ? "Pause" : "Play";
async function start() {
  const bytes = Uint8Array.from(atob(window.KAPITZA), char => char.charCodeAt(0));
  const decoded = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  data = await new Response(decoded).json();
  loadPreset();
  requestAnimationFrame(refresh);
}
start().catch(error => { status.textContent = error.message; });
