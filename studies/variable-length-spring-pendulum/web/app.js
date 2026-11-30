"use strict";

const data = globalThis.PENDULUM_DATA;
const mechanics = {
  fixed: { title: "Fixed rod", detail: "Locked length · cart drive", color: "#a8c9ff" },
  passive: { title: "Passive spring", detail: "Free slider · cart drive", color: "#71dcc3" },
  active: { title: "Active spring", detail: "Motorized slider · dual drive", color: "#ffba78" },
};
const descriptions = {
  fast: "Fast references start at hanging rest and settle at the same upright state. Each trace uses its own optimized duration.",
  work: "A common 2.50 s deadline. The optimizer minimizes absolute mechanical work summed across both drives.",
  disturbed: "The cart receives a +0.22 N·s impulse 42% into each fast reference. Sampled feedback brings the system back to balance.",
  height: "After swing-up, the active slider moves to 0.62 m, 0.39 m and back to 0.50 m. Each cart receives a +0.34 N·s impulse during upright balance.",
};

const panels = {};
const template = document.querySelector("#panel");
for (const [mode, details] of Object.entries(mechanics)) {
  const fragment = template.content.cloneNode(true);
  const root = fragment.querySelector("article");
  root.style.setProperty("--accent", details.color);
  root.querySelector("h2").textContent = details.title;
  root.querySelector(".mode-description").textContent = details.detail;
  root.querySelector(".rig").setAttribute("aria-label", `${details.title} computed trajectory`);
  const names = ["cart", "rod", "slider", "bob", "counterweight", "coil", "stage", "length",
    "spring-state", "radial-marker", "radial-speed", "cart-force", "radial-force", "spring-energy", "flash"];
  panels[mode] = Object.fromEntries(names.map((name) => [name, root.querySelector(`.${name}`)]));
  panels[mode].root = root;
  document.querySelector("#panels").append(fragment);
}

const play = document.querySelector("#play");
const reset = document.querySelector("#reset");
const scrub = document.querySelector("#scrub");
const clock = document.querySelector("#clock");
const speed = document.querySelector("#speed");
const showWork = document.querySelector("#show-work");
const legend = document.querySelector("#legend");

const series = [
  { name: "Kinetic", index: 7, color: "#a8c9ff" },
  { name: "Gravity", index: 8, color: "#c1a3fb" },
  { name: "Spring", index: 9, color: "#71dcc3" },
  { name: "Cart work", index: 10, color: "#ffba78", dashed: true },
  { name: "Radial work", index: 11, color: "#f88c9e", dashed: true },
];
function addSvg(parent, tag, attributes, label) {
  const item = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [key, value] of Object.entries(attributes)) item.setAttribute(key, value);
  if (label !== undefined) item.textContent = label;
  parent.append(item);
  return item;
}
let scene = "fast";
let plot = "active";
let time = 0;
let playing = !matchMedia("(prefers-reduced-motion: reduce)").matches;
let endTime = 0;
const chartBounds = { left: 44, right: 739, top: 18, bottom: 173 };
const grid = document.querySelector("#grid");
const curves = document.querySelector("#lines");
const cursor = document.querySelector("#cursor");
const xChart = (seconds) => chartBounds.left + (chartBounds.right - chartBounds.left) * seconds / endTime;

function rowAt(rows, elapsed) {
  let lo = 0;
  let hi = rows.length;
  while (lo + 1 < hi) {
    const mid = Math.floor((lo + hi) / 2);
    if (rows[mid][0] <= elapsed) lo = mid;
    else hi = mid;
  }
  const left = rows[lo];
  const right = rows[hi];
  if (!right) return left;
  const fraction = (elapsed - left[0]) / (right[0] - left[0]);
  return left.map((value, index) => index === 5 || index === 6 ? value :
    value + fraction * (right[index] - value));
}

function drawChart() {
  const track = data.scenes[scene][plot];
  const visible = series.filter((entry) => showWork.checked || !entry.dashed);
  legend.replaceChildren();
  for (const entry of visible) {
    const label = document.createElement("span");
    const line = document.createElement("i");
    line.style.color = entry.color;
    if (entry.dashed) line.style.borderTopStyle = "dashed";
    label.append(line, entry.name);
    legend.append(label);
  }
  const allValues = track.rows.flatMap((row) => visible.map((entry) => row[entry.index]));
  const highest = Math.max(...allValues);
  const tick = [0.5, 1, 2, 4, 5, 8, 10].find((value) => value * 4 >= highest) ?? 12;
  const y = (joules) => chartBounds.bottom -
    joules * (chartBounds.bottom - chartBounds.top) / (4 * tick);
  grid.replaceChildren();
  curves.replaceChildren();
  addSvg(grid, "text", { x: 9, y: 13 }, "J");
  for (let i = 0; i <= 4; ++i) {
    const height = y(i * tick);
    addSvg(grid, "line", { x1: chartBounds.left, y1: height, x2: chartBounds.right,
      y2: height, class: "chart-grid" });
    addSvg(grid, "text", { x: 37, y: height + 3, "text-anchor": "end" }, i * tick);
  }
  for (let i = 0; i <= 5; ++i) {
    const seconds = i * endTime / 5;
    addSvg(grid, "text", { x: xChart(seconds), y: 195, "text-anchor": "middle" }, `${seconds.toFixed(1)} s`);
  }
  for (const [instant, kind] of [[track.arrival, "arrival"], ...track.events.map((event) => [event[0], "event"])]) {
    const x = xChart(instant);
    const marker = addSvg(grid, "line", { x1: x, x2: x, y1: chartBounds.top,
      y2: chartBounds.bottom, class: `chart-${kind}` });
    addSvg(marker, "title", {}, kind === "arrival" ? "Upright feedback begins" : "Cart impulse");
  }
  for (const entry of visible) {
    const points = track.rows.map((row) => [xChart(row[0]).toFixed(2), y(row[entry.index]).toFixed(2)]);
    points.push([chartBounds.right, points.at(-1)[1]]);
    addSvg(curves, "polyline", { points: points.map((point) => point.join(",")).join(" "),
      fill: "none", stroke: entry.color, "stroke-width": 1.75,
      "stroke-dasharray": entry.dashed ? "5 3" : "none" });
  }
  cursor.replaceChildren();
  addSvg(cursor, "line", { x1: 0, x2: 0, y1: chartBounds.top, y2: chartBounds.bottom, class: "chart-cursor" });
}

function coilPath(tip) {
  const guide = -14;
  const last = tip + 7;
  let path = `M0 ${guide}`;
  for (let i = 0; i <= 18; ++i) {
    const x = i === 0 || i === 18 ? 0 : i % 2 === 0 ? -5 : 5;
    const y = guide + (last - guide) * i / 18;
    path += ` L${x} ${y.toFixed(2)}`;
  }
  return path;
}

function paint() {
  for (const [mode, view] of Object.entries(panels)) {
    const track = data.scenes[scene][mode];
    const [, x, theta, displacement, radialSpeed, cartForce, radialForce, , , springEnergy] = rowAt(track.rows, time);
    const pixels = 126;
    const length = data.length + displacement;
    const tip = -pixels * length;
    const sinceArrival = time - track.arrival;
    const stage = time < track.arrival ? "Swing-up" :
      scene === "height" && mode === "active" && sinceArrival >= .40 && sinceArrival < 3.50 ?
        "Height control" : "Balance";
    view.cart.setAttribute("transform", `translate(${175 + x * pixels} 117)`);
    view.rod.setAttribute("transform", `rotate(${theta * 180 / Math.PI})`);
    view.slider.setAttribute("y2", tip);
    view.bob.setAttribute("cy", tip);
    view.counterweight.setAttribute("cy", pixels * displacement);
    view.coil.setAttribute("d", mode === "fixed" ? "" : coilPath(tip));
    view.flash.setAttribute("opacity", track.events.some(([t]) => time >= t && time - t < .34) ? 1 : 0);
    view.stage.textContent = stage;
    view.length.textContent = `${length.toFixed(3)} m`;
    view["radial-speed"].textContent = `Radial speed ${radialSpeed.toFixed(2)} m/s`;
    view["cart-force"].textContent = `${cartForce.toFixed(2)} N`;
    view["radial-force"].textContent = mode === "active" ? `${radialForce.toFixed(2)} N` : "—";
    view["spring-energy"].textContent = `${springEnergy.toFixed(3)} J`;
    view["radial-marker"].style.left = `${50 + 50 * displacement / data.stroke}%`;
    const springState = mode === "fixed" ? "Locked" :
      displacement < -.002 ? "Compressed" : displacement > .002 ? "Stretched" : "Rest length";
    view["spring-state"].textContent = springState;
    view.root.style.setProperty("--spring", springState === "Compressed" ? "#ffba78" :
      springState === "Stretched" ? "#71dcc3" : "#9cafc6");
  }
  cursor.setAttribute("transform", `translate(${xChart(time)} 0)`);
  scrub.value = Math.round(1000 * time / endTime);
  clock.value = `${time.toFixed(2)} / ${endTime.toFixed(2)} s`;
}

function setPlaying(value) {
  playing = value;
  play.textContent = value ? "Pause" : "Play";
  play.setAttribute("aria-label", `${play.textContent} playback`);
}

function selectScene(next) {
  scene = next;
  time = 0;
  endTime = Math.max(...Object.values(data.scenes[scene]).map((track) => track.rows.at(-1)[0]));
  for (const button of document.querySelectorAll("[data-scene]")) {
    button.setAttribute("aria-pressed", String(button.dataset.scene === scene));
  }
  document.querySelector("#description").textContent = descriptions[scene];
  drawChart();
  paint();
}

for (const button of document.querySelectorAll("[data-scene]")) {
  button.addEventListener("click", () => selectScene(button.dataset.scene));
}
for (const button of document.querySelectorAll("[data-plot]")) {
  button.addEventListener("click", () => {
    plot = button.dataset.plot;
    for (const choice of document.querySelectorAll("[data-plot]")) {
      choice.setAttribute("aria-pressed", String(choice === button));
    }
    drawChart();
    paint();
  });
}
play.addEventListener("click", () => setPlaying(!playing));
showWork.addEventListener("change", () => {
  drawChart();
  paint();
});
reset.addEventListener("click", () => {
  time = 0;
  paint();
});
scrub.addEventListener("input", () => {
  setPlaying(false);
  time = endTime * Number(scrub.value) / 1000;
  paint();
});

let previous = performance.now();
function frame(timestamp) {
  const elapsed = Math.min(timestamp - previous, 80) / 1000;
  previous = timestamp;
  if (playing) {
    time = (time + elapsed * Number(speed.value)) % endTime;
    paint();
  }
  requestAnimationFrame(frame);
}

selectScene(scene);
setPlaying(playing);
requestAnimationFrame(frame);
