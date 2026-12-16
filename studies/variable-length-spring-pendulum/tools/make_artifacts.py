"""Build the offline browser trajectories and script-free README animation."""

import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as xml

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiment import SCENARIOS, metrics, references, simulate
from model import LIMITS, MODES, PARAMS

ROOT = Path(__file__).resolve().parents[1]
COLORS = {"fixed": "#a8c9ff", "passive": "#71dcc3", "active": "#ffba78"}
LABELS = {"fixed": "Fixed rod", "passive": "Passive spring", "active": "Active spring"}


def sample(run, times):
    """Interpolate dense output, taking the right limit at impulse times."""
    time = np.asarray(run.time)
    states = np.asarray(run.states)[:, [0, 1, 2, 5]]
    return np.column_stack((times, *(np.interp(times, time, col) for col in
                                    np.column_stack((states, run.command, run.energy,
                                                     np.asarray(run.work)[:, 3:5])).T)))


def browser_data(runs):
    scenes = {}
    for scenario, results in runs.items():
        scenes[scenario] = {}
        for mode, run in results.items():
            event_times = [event[0] for event in run.events]
            uniform = np.linspace(0, run.time[-1], round(50 * run.time[-1]) + 1)
            times = {round(t, 6): t for t in uniform}
            for t in [run.arrival, *(t - 0.00002 for t in event_times), *event_times]:
                times[round(t, 6)] = t
            rows = np.round(sample(run, [times[t] for t in sorted(times)]), 6)
            rows[abs(rows) < 0.0000005] = 0
            scenes[scenario][mode] = {"arrival": round(run.arrival, 6),
                                      "events": [[round(t, 6), j] for t, j in run.events],
                                      "rows": rows.tolist()}
    return {"length": PARAMS.length, "stroke": LIMITS.radial_travel, "scenes": scenes}


def add(parent, tag, **attributes):
    return xml.SubElement(parent, tag, {name.replace("_", "-"): str(value)
                                        for name, value in attributes.items()})


def label(parent, text, x, y, size, fill="#aabbd0", anchor="start", weight=400):
    add(parent, "text", x=x, y=y, font_size=size, fill=fill,
        text_anchor=anchor, font_weight=weight).text = text


def coil_path(tip):
    base = -14
    points = [(0 if i in (0, 18) else (-4 if i % 2 == 0 else 4),
               base + (tip + 7 - base) * i / 18) for i in range(19)]
    return "M" + "L".join(f"{x},{y:.1f}" for x, y in points)


def animation(runs):
    duration = 3.0
    times = np.linspace(0, duration, 121)
    root = xml.Element("svg", xmlns="http://www.w3.org/2000/svg", viewBox="0 0 1090 345",
                       role="img", attrib={"aria-labelledby": "title description"})
    add(root, "title", id="title").text = "Variable-length spring pendulum swing-up"
    add(root, "desc", id="description").text = (
        "Synchronized numerical trajectories for rigid, passive spring, and active spring modes "
        "with a common upright endpoint. Each mode displays the computed swing time and actuator work."
    )
    add(root, "style").text = (
        "text{font-family:system-ui,sans-serif} .numbers{font-variant-numeric:tabular-nums}"
    )
    add(root, "rect", width=1090, height=345, rx=13, fill="#0b1018")
    label(root, "VARIABLE-LENGTH SPRING PENDULUM", 21, 29, 15, "#e6eef9", weight=700)
    label(root, "Fast swing-up  ·  synchronized simulation", 1069, 29, 13, anchor="end")

    def animate(node, attribute, values, transform=None, discrete=False):
        kind = "animateTransform" if transform else "animate"
        element = add(node, kind, attributeName=attribute, dur=f"{duration:.1f}s",
                      values=";".join(str(v) for v in values), repeatCount="indefinite")
        if transform:
            element.set("type", transform)
        if discrete:
            element.set("calcMode", "discrete")

    for index, mode in enumerate(MODES):
        run = runs[mode]
        stats = metrics(run)
        color = COLORS[mode]
        panel = add(root, "g", transform=f"translate({19 + 353 * index} 46)")
        add(panel, "rect", width=346, height=279, rx=10, fill="#121b28", stroke="#26354a")
        add(panel, "path", d="M13 1H333", fill="none", stroke=color, stroke_width=1.1)
        label(panel, LABELS[mode], 14, 25, 16, color, weight=650)
        label(panel, f"{stats['time']:.2f} s", 330, 25, 16, "#e6eef9", "end", 650)
        add(panel, "path", d="M42 43V224M107 43V224M173 43V224M239 43V224M304 43V224"
            "M24 67H322M24 114H322M24 161H322M24 208H322",
            fill="none", stroke="#253447", stroke_width=0.7)
        add(panel, "path", d="M62 150H284M62 155H284M62 147v8m111-8v8m111-8v8",
            fill="none", stroke="#526781", stroke_width=1)

        motion = sample(run, times)
        px = 126
        translations = [f"{173 + px * x:.2f} 139" for x in motion[:, 1]]
        cart = add(panel, "g", transform=f"translate({translations[0]})")
        animate(cart, "transform", translations, "translate")
        add(cart, "rect", x=-19, y=-5, width=38, height=14, rx=3,
            fill="#263951", stroke=color)
        for x in (-10, 10):
            add(cart, "circle", cx=x, cy=10, r=2.7, fill="#c5d0df")
        if mode != "fixed":
            r0 = px * PARAMS.length
            a0 = np.deg2rad(68)
            add(cart, "path",
                d=f"M{-r0 * np.sin(a0):.1f} {-r0 * np.cos(a0):.1f} A{r0:.1f} {r0:.1f} 0 0 1 {r0 * np.sin(a0):.1f} {-r0 * np.cos(a0):.1f}",
                fill="none", stroke="#475569", stroke_width=1.0, stroke_dasharray="3 4")
        rotation = [f"{angle:.2f}" for angle in np.rad2deg(motion[:, 2])]
        rod = add(cart, "g", transform=f"rotate({rotation[0]})")
        animate(rod, "transform", rotation, "rotate")
        add(rod, "line", x1=0, x2=0, y1=21, y2=-45,
            stroke="#63758e", stroke_width=3.6, stroke_linecap="round")
        tips = np.round(-px * (PARAMS.length + motion[:, 3]), 2)
        shaft = add(rod, "line", x1=0, x2=0, y1=0, y2=tips[0],
                    stroke="#a7bacf", stroke_width=1.7)
        bob = add(rod, "circle", cx=0, cy=tips[0], r=5.7, fill=color, stroke="#0d1520")
        add(rod, "circle", cx=0, cy=tips[0], r=7.2, fill="none", stroke="#8b9db4",
            stroke_width=0.7, stroke_dasharray="2 3")
        if mode != "fixed":
            animate(shaft, "y2", tips)
            animate(bob, "cy", tips)
            path = add(rod, "path", d=coil_path(tips[0]), fill="none", stroke="#9cafc6",
                       stroke_width=1.5, stroke_linejoin="round")
            animate(path, "d", [coil_path(tip) for tip in tips])
            spring_colors = [("#ffba78" if s < -0.002 else "#71dcc3" if s > 0.002 else "#9cafc6")
                             for s in motion[:, 3]]
            animate(path, "stroke", spring_colors, discrete=True)
            counterweight = add(rod, "circle", cx=0, cy=0, r=3.8,
                                fill="#63758e", stroke="#c5d0df", stroke_width=0.7)
            animate(counterweight, "cy", np.round(px * motion[:, 3], 2))
        add(cart, "circle", cx=0, cy=0, r=2.8, fill="#edf1f7")
        add(panel, "path", d="M15 230H331", stroke="#26354a")
        label(panel, "ACTUATOR WORK", 15, 252, 10)
        label(panel, f"{sum(stats['work']):.2f} J", 154, 253, 14, "#e6eef9", "end", 600)
        label(panel, "PEAK CART FORCE", 178, 252, 10)
        label(panel, f"{stats['peak_force'][0]:.2f} N", 331, 253, 14, "#e6eef9", "end", 600)
        add(panel, "rect", x=15, y=264, width=316, height=3, rx=1.5, fill="#24354b")
        progress = add(panel, "rect", x=15, y=264, width=0, height=3, rx=1.5, fill=color)
        animate(progress, "width", np.round(316 * np.minimum(times / stats["time"], 1), 1))
    xml.indent(root)
    return xml.tostring(root, encoding="unicode") + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT)
    args = parser.parse_args()
    stored = references()
    runs = {}
    for scenario in SCENARIOS:
        group = "work" if scenario == "work" else "fast"
        runs[scenario] = {mode: simulate(mode, stored[group][mode], scenario) for mode in MODES}
    (args.output / "web").mkdir(parents=True, exist_ok=True)
    payload = json.dumps(browser_data(runs), separators=(",", ":"), allow_nan=False)
    (args.output / "web" / "trajectory-data.js").write_text(
        "// Generated by tools/make_artifacts.py.\nglobalThis.PENDULUM_DATA = " + payload + ";\n")
    (args.output / "animation.svg").write_text(animation(runs["fast"]))


if __name__ == "__main__":
    main()
