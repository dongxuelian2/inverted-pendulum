"""Render a compact SVG contact sheet from an exported simulation, using only stdlib."""

import argparse
from bisect import bisect_right
import json
from pathlib import Path
from xml.etree import ElementTree as ET


def render(run):
    width, height, scale = 960, 224, 78
    doc = ET.Element("svg", {"xmlns": "http://www.w3.org/2000/svg",
                             "viewBox": f"0 0 {width} {height}", "role": "img"})

    def add(tag, text=None, **attributes):
        child = ET.SubElement(doc, tag, {key.replace("_", "-"): str(value)
                                         for key, value in attributes.items()})
        child.text = text
        return child

    add("title", "Computed swing-up through the staggered posts")
    add("rect", width=width, height=height, fill="#11191d", rx=10)
    add("text", run["scene"]["name"] + " | closed-loop simulation", x=16, y=23,
        font_family="sans-serif", font_size=14, fill="#e7f3ef")
    (left, right), (bottom, top) = run["scene"]["walls"]
    swing = run["switch_time"]
    frames = (0., .28 * swing, .40 * swing, .54 * swing, .68 * swing, swing + .15)
    length = sum(run["plant"]["lengths"])
    for i, t in enumerate(frames):
        center = 86 + i * 157
        pivot_y = 113

        def xy(point):
            x, y = point
            return round(center + scale * x, 2), round(pivot_y - scale * y, 2)

        x0, y0 = xy((left, top))
        add("rect", x=x0, y=y0, width=scale * (right - left), height=scale * (top - bottom),
            fill="#182529", stroke="#53666a")
        add("line", x1=center, y1=pivot_y, x2=center, y2=pivot_y - length * scale,
            stroke="#9daeb1", stroke_dasharray="3 3")
        for x, y, radius in run["scene"]["disks"]:
            cx, cy = xy((x, y))
            add("circle", cx=cx, cy=cy, r=radius * scale, fill="#6a4437", stroke="#e6a478")
        index = bisect_right(run["time"], t) - 1
        points = [xy(p) for p in run["joints"][index]]
        for a, b, color in zip(points, points[1:], ("#7ee5c3", "#afa6ff", "#f9c782")):
            add("line", x1=a[0], y1=a[1], x2=b[0], y2=b[1], stroke=color,
                stroke_width=2 * run["plant"]["radius"] * scale, stroke_linecap="round")
        for j, (cx, cy) in enumerate(points):
            add("circle", cx=cx, cy=cy, r=3.3 if j == 0 else 2.2, fill="#11191d", stroke="#c5dcda")
        add("text", f"{run['time'][index]:.2f} s", x=center, y=209, text_anchor="middle",
            font_family="monospace", font_size=12, fill="#a7bdbe")
    ET.indent(doc)
    return ET.tostring(doc, encoding="unicode") + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run = json.loads(args.run.read_text(encoding="utf-8"))
    args.output.write_text(render(run), encoding="utf-8")


if __name__ == "__main__":
    main()
