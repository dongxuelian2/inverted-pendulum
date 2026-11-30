const $ = id => document.getElementById(id);
const svgNS = "http://www.w3.org/2000/svg";
const colors = { mint: "#7ee5c3", violet: "#afa6ff", yellow: "#f9c782", dim: "#91a6ad" };
const scenesText = {
  slalom: ["Staggered posts", "Two posts flank the pivot. The links fold around the lower post and extend beside the upper post."],
  gates: ["Offset gates", "Three posts and asymmetric walls shape an offset passage. The default swing is to the left."],
  keyhole: ["Keyhole bend", "A post near the wall narrows the turn. Two other posts restrict the approach and exit."],
};
const field = name => $("settings").elements.namedItem(name);
const auditUnits = ["mm", "mm", "°", "rad/s", "N·m"];
const auditFactors = [1000, 1000, 180 / Math.PI, 1, 1];
const bounds = { x: 35, y: 12, w: 294, h: 92 };
let presets, defaultPlant, data, currentTime = 0, frameId = 0, lastTick = 0;
let busy = false;
let linkEls = [], jointEls = [], cursors = [], chartMaximum = 1;

function element(parent, tag, attributes = {}, label) {
  const node = document.createElementNS(svgNS, tag);
  for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, value);
  if (label !== undefined) node.textContent = label;
  parent.append(node);
  return node;
}

function attrs(node, values) {
  for (const [key, value] of Object.entries(values)) node.setAttribute(key, value);
}

function showStatus(message, state = "") {
  $("status").textContent = message;
  $("status").dataset.state = state;
}

function round(value, precision = 2) {
  return value.toFixed(precision);
}

function numbered(value) {
  return Number.isFinite(value) ? (Math.abs(value) >= 100 ? round(value, 0) : round(value)) : "—";
}

function setupArena(scene, plant) {
  const [[left, right], [bottom, top]] = scene.walls;
  const w = right - left;
  const h = top - bottom;
  const length = plant.lengths.reduce((total, segment) => total + segment, 0);
  const room = .12;
  $("arena").setAttribute("viewBox", [left - room, -top - room, w + 2 * room, h + 2 * room].join(" "));
  const chamber = $("chamber");
  const obstacles = $("obstacles");
  const mechanism = $("mechanism");
  [chamber, obstacles, mechanism].forEach(group => group.replaceChildren());
  element(chamber, "rect", { x: left, y: -top, width: w, height: h, fill: "#142127" });
  element(chamber, "rect", { x: left, y: -top, width: w, height: h, fill: "url(#grid)",
    stroke: "#697e85", "stroke-width": .006, rx: .005 });
  element(chamber, "path", { d: `M ${left} 0 H ${right} M 0 ${-top} V ${-bottom}`,
    fill: "none", stroke: "#60777e", "stroke-width": .003, "stroke-dasharray": ".016 .016" });
  element(chamber, "path", { d: `M 0 0 V ${-length}`, fill: "none", stroke: "#a6babd",
    "stroke-width": .008, opacity: ".8", "stroke-dasharray": ".024 .018" });
  element(chamber, "circle", { cx: 0, cy: -length, r: .017, fill: "none",
    stroke: "#a6babd", "stroke-width": .005 });
  element(chamber, "text", { x: right - .036, y: -top + .072, fill: "#a3b7bb",
    "font-size": ".035", "text-anchor": "end" }, `${round(w)} × ${round(h)} m`);
  scene.disks.forEach(([x, y, radius], i) => {
    const group = element(obstacles, "g");
    element(group, "title", {}, `Obstacle ${i + 1} · radius ${round(radius * 1000, 0)} mm`);
    element(group, "circle", { cx: x, cy: -y, r: radius, fill: "#523a31",
      stroke: "#e9a877", "stroke-width": .006 });
    element(group, "circle", { cx: x, cy: -y, r: radius, fill: "url(#hatch)" });
    element(group, "circle", { cx: x, cy: -y, r: .008, fill: "#edb78d" });
  });
  element(mechanism, "circle", { cx: 0, cy: 0, r: .059, fill: "#142127",
    stroke: "#55767b", "stroke-width": .007 });
  linkEls = [colors.mint, colors.violet, colors.yellow].map(stroke => element(mechanism, "line", {
    stroke, "stroke-width": 2 * plant.radius, "stroke-linecap": "round",
  }));
  jointEls = Array.from({ length: 4 }, (_, i) => element(mechanism, "circle", {
    r: i === 0 ? .031 : .021, fill: "#1a252a", stroke: i === 0 ? colors.mint : "#e6f2f0",
    "stroke-width": i === 0 ? .006 : .0045,
  }));
  drawLinks([[0, 0], ...plant.lengths.map((_, i) => [
    0, -plant.lengths.slice(0, i + 1).reduce((a, b) => a + b, 0),
  ])]);
  $("history").setAttribute("d", "");
}

function drawLinks(points) {
  points.forEach(([x, y], i) => {
    attrs(jointEls[i], { cx: x, cy: -y });
    if (i > 0) attrs(linkEls[i - 1], { x1: points[i - 1][0], y1: -points[i - 1][1], x2: x, y2: -y });
  });
}

function chartLine(parent, points, color, width, dash = "") {
  return element(parent, "path", {
    d: points.map(([x, y], i) => `${i ? "L" : "M"}${round(x, 2)} ${round(y, 2)}`).join(" "),
    fill: "none", stroke: color, "stroke-width": width, "stroke-dasharray": dash,
    "stroke-linejoin": "round", "vector-effect": "non-scaling-stroke",
  });
}

function chart(id, series, minimum, maximum, limits = []) {
  const target = $(id);
  target.replaceChildren();
  const { x, y, w, h } = bounds;
  const toX = t => x + t * w / chartMaximum;
  const toY = v => y + h * (maximum - v) / Math.max(maximum - minimum, 1e-6);
  const label = (x, y, text, anchor = "start") => element(target, "text", {
    x, y, fill: "#a0b0b5", "font-size": 9, "font-family": "monospace", "text-anchor": anchor,
  }, text);
  for (const v of [minimum, (minimum + maximum) / 2, maximum]) {
    const pos = toY(v);
    chartLine(target, [[x, pos], [x + w, pos]], "#314146", 1);
    label(x - 5, pos + 3, Math.abs(v) < .01 ? "0" : Number(v.toPrecision(3)).toString(), "end");
  }
  for (const t of [0, chartMaximum / 2, chartMaximum]) {
    const pos = toX(t);
    chartLine(target, [[pos, y], [pos, y + h]], "#314146", 1);
    label(pos, y + h + 16, round(t, 1) + " s", "middle");
  }
  for (const lim of limits) chartLine(target, [[x, toY(lim)], [x + w, toY(lim)]], colors.dim, 1, "5 4");
  if (data) {
    const mark = (t, color) => chartLine(target, [[toX(t), y], [toX(t), y + h]], color, 1, "2 4");
    mark(data.switch_time, "#77858a");
    if (data.kick_time !== null) mark(data.kick_time, colors.yellow);
    series.forEach(({ values, color }) => chartLine(target, values.map((v, i) => [
      toX(data.time[i]), toY(v),
    ]), color, 1.45));
    cursors.push(chartLine(target, [[x, y], [x, y + h]], "#e7f3ef", 1));
  }
}

function drawCharts() {
  cursors = [];
  chartMaximum = data ? data.time.at(-1) : 5;
  if (!data) {
    chart("torque-chart", [], -12, 12);
    chart("energy-chart", [], 0, 15);
    chart("clearance-chart", [], 0, 300);
    return;
  }
  const pick = (values, color) => ({ values, color });
  const limit = data.scene.torque_max;
  chart("torque-chart", [pick(data.torque, colors.mint)], -limit * 1.13, limit * 1.13, [-limit, limit]);
  const kinetic = data.energy.map(([v]) => v);
  const potential = data.energy.map(([, v]) => v);
  const total = data.energy.map(([k, v]) => k + v);
  chart("energy-chart", [pick(kinetic, colors.violet), pick(potential, colors.yellow),
    pick(total, colors.mint)], 0, Math.max(...total) * 1.08);
  const env = data.margins.map(v => v[0] * 1000);
  const self = data.margins.map(v => v[1] * 1000);
  chart("clearance-chart", [pick(env, colors.mint), pick(self, colors.violet)],
    Math.min(0, ...env, ...self) * 1.1, Math.max(...env, ...self, 1) * 1.06, [0]);
}

function sampleIndex(t) {
  let left = 0;
  let right = data.time.length;
  while (left < right) {
    const mid = (left + right) >>> 1;
    if (data.time[mid] <= t + 1e-10) left = mid + 1;
    else right = mid;
  }
  return Math.max(0, left - 1);
}

function display(t) {
  if (!data) return;
  currentTime = Math.max(0, Math.min(t, chartMaximum));
  const i = sampleIndex(currentTime);
  const [k, v] = data.energy[i];
  $("clock").textContent = round(currentTime) + " s";
  $("timeline").value = currentTime;
  let phase = currentTime < data.switch_time ? "Swing-up" : "Upright feedback";
  if (currentTime === 0) phase = "Hanging";
  if (data.kick_time !== null && Math.abs(currentTime - data.kick_time) < .09) phase = "Impulse";
  $("phase").textContent = phase;
  drawLinks(data.joints[i]);
  const first = sampleIndex(Math.max(0, currentTime - 1.15));
  const trace = data.joints.slice(first, i + 1).map(points => points[3]);
  $("history").setAttribute("d", trace.map(([x, y], j) => `${j ? "L" : "M"}${round(x, 5)} ${round(-y, 5)}`).join(" "));
  $("torque-now").textContent = numbered(data.torque[i]);
  $("energy-now").textContent = numbered(k + v);
  $("clearance-now").textContent = numbered(data.margins[i][0] * 1000);
  const pos = bounds.x + currentTime * bounds.w / chartMaximum;
  cursors.forEach(node => node.setAttribute("d", `M ${pos} ${bounds.y} V ${bounds.y + bounds.h}`));
}

function stop() {
  cancelAnimationFrame(frameId);
  frameId = 0;
  lastTick = 0;
  $("play").textContent = "▶ Play";
  $("play").setAttribute("aria-label", "Play trajectory");
}

function tick(now) {
  if (lastTick) display(currentTime + (now - lastTick) / 1000 * Number($("rate").value));
  lastTick = now;
  if (currentTime >= chartMaximum) stop();
  else frameId = requestAnimationFrame(tick);
}

function play() {
  if (!data) return;
  if (frameId) { stop(); return; }
  if (currentTime >= chartMaximum) display(0);
  $("play").textContent = "Ⅱ Pause";
  $("play").setAttribute("aria-label", "Pause trajectory");
  frameId = requestAnimationFrame(tick);
}

function controls(enabled) {
  ["play", "restart", "timeline", "export"].forEach(id => { $(id).disabled = !enabled; });
}

function resetTrace() {
  stop();
  data = undefined;
  controls(false);
  $("clock").textContent = "0.00 s";
  $("phase").textContent = "Hanging";
  $("timeline").value = 0;
  document.querySelectorAll(".chart output, #audit-values dd").forEach(node => {
    node.textContent = "—";
    node.classList.remove("warning");
  });
  drawCharts();
}

function loadScene() {
  const key = $("scene").value;
  const scene = presets[key];
  field("duration").value = scene.duration;
  field("torque").value = scene.torque_max;
  field("obstacles").value = 1;
  field("width").value = 1;
  $("scene-description").textContent = scenesText[key][1];
  $("scene-caption").textContent = `${scenesText[key][0]} · ${scene.disks.length} obstacles`;
  setupArena(scene, defaultPlant);
}

function showSolution(result) {
  data = result;
  setupArena(data.scene, data.plant);
  drawCharts();
  const passed = data.status === "passed";
  const message = passed ? "Verified rollout" : (data.continuous_pass ? "Did not settle" : "Constraint check failed");
  showStatus(message, passed ? "passed" : "error");
  const value = data.lower[0] * 1000;
  $("result-message").textContent = `Solved in ${round(data.solve_seconds, 1)} s · environment clearance ≥ ${numbered(value)} mm.`;
  document.querySelectorAll("#audit-values dd").forEach((node, i) => {
    node.textContent = `${numbered(data.lower[i] * auditFactors[i])} ${auditUnits[i]}`;
    node.classList.toggle("warning", data.lower[i] < 0 || (i === 0 && data.lower[0] === 0));
  });
  $("timeline").max = chartMaximum;
  controls(true);
  display(0);
}

async function solve(event) {
  event?.preventDefault();
  if (busy || !presets) return;
  const form = Object.fromEntries(new FormData($("settings")));
  for (const name of ["duration", "torque", "obstacles", "width", "kick"]) form[name] = Number(form[name]);
  form.kick /= 1000;
  const preset = presets[form.scene];
  setupArena({
    ...preset,
    walls: [preset.walls[0].map(x => x * form.width), preset.walls[1]],
    disks: preset.disks.map(([x, y, r]) => [x, y, r * form.obstacles]),
  }, defaultPlant);
  resetTrace();
  busy = true;
  $("solve").disabled = true;
  $("scene").disabled = true;
  $("solve").textContent = "Solving…";
  $("result-message").textContent = "Computing the trajectory and checking the full feedback rollout.";
  showStatus("Solving", "pending");
  try {
    const response = await fetch("/api/solve", {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(form),
    });
    const result = await response.json();
    if (!response.ok) {
      const messages = {
        search_exhausted: "Search found no validated trajectory",
        invalid: "Invalid parameters or endpoints",
        busy: "Solver is busy",
        numerical_error: "Numerical error",
      };
      showStatus(messages[result.status] || "Solve failed", "error");
      $("result-message").textContent = result.message || "Check the server log.";
    } else {
      showSolution(result);
      if (!window.matchMedia("(prefers-reduced-motion: reduce)").matches) play();
    }
  } catch {
    showStatus("Solver is unavailable", "error");
    $("result-message").textContent = "Check that the local lab server is running.";
  } finally {
    busy = false;
    $("solve").disabled = false;
    $("scene").disabled = false;
    $("solve").textContent = "Solve and verify ↗";
  }
}

$("settings").addEventListener("submit", solve);
$("scene").addEventListener("change", () => { loadScene(); $("settings").requestSubmit(); });
$("play").addEventListener("click", play);
$("restart").addEventListener("click", () => { stop(); display(0); });
$("timeline").addEventListener("input", event => { stop(); display(Number(event.target.value)); });
$("export").addEventListener("click", () => {
  if (!data) return;
  const url = URL.createObjectURL(new Blob([JSON.stringify(data)], { type: "application/json" }));
  const link = document.createElement("a");
  link.href = url;
  link.download = `triple-pendulum-${data.request.scene}.json`;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});
for (const id of ["torque-chart", "energy-chart", "clearance-chart"]) {
  $(id).addEventListener("pointerdown", event => {
    if (!data) return;
    const svg = $(id);
    const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(svg.getScreenCTM().inverse());
    stop();
    display((point.x - bounds.x) * chartMaximum / bounds.w);
  });
}

drawCharts();
try {
  const response = await fetch("/api/scenes");
  if (!response.ok) throw new Error("Scene request failed");
  ({ scenes: presets, plant: defaultPlant } = await response.json());
  for (const key of Object.keys(presets)) $("scene").append(new Option(scenesText[key][0], key));
  loadScene();
  $("solve").disabled = false;
  $("settings").requestSubmit();
} catch {
  showStatus("Could not load scenes", "error");
  $("result-message").textContent = "Open this page from the local lab server.";
}
