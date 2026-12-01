"""Generate the cube's WebGL data and looping projected SVG."""

import base64
import gzip
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from control import Setup, allocation
from experiment import ROOT, display, display_impact, falling_cube, summarize, transfer
from model import Cube


def svg(model, run):
    frames = np.linspace(0,len(run["t"])-1,110).round().astype(int)
    times = run["t"][frames]
    duration = f"{times[-1]:.3f}s"
    key = ";".join(f"{t/times[-1]:.6f}" for t in times)
    view = np.array([[.82,-.57,0.],[-.28,-.38,-.88]])
    paths = run["vertices"][frames] @ view.T * 875 + [382,317]
    panel = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 460" role="img" aria-labelledby="title desc">',
        '<title id="title">Reaction-wheel cube</title>',
        '<desc id="desc">A reaction-wheel cube preloads its rotors on its face, rises onto an edge, then balances on a vertex.</desc>',
        '<rect width="900" height="460" rx="18" fill="#101c2b"/><g font-family="system-ui,sans-serif">',
        '<text x="36" y="50" fill="#f5f8ff" font-weight="650" font-size="28">Reaction-wheel cube</text>',
        '<text x="36" y="78" fill="#a8bbd3" font-size="14">Face · edge · vertex, with a momentum kick after capture</text>',
        '<rect x="36" y="101" width="828" height="326" rx="12" fill="#17283c"/>',
    ]
    for u in np.arange(-.19,.39,.065):
        for axes in (np.array([[u,-.19,0.],[u,.30,0.]]),np.array([[-.19,u,0.],[.40,u,0.]])):
            (x,y),(z,w) = axes@view.T*875+[382,317]
            if min(y,w) > 103 and max(y,w)<424:
                panel.append(f'<path d="M{x:.1f} {y:.1f}L{z:.1f} {w:.1f}" stroke="#354c67" opacity=".6"/>')
    for i, start in enumerate(model.vertices):
        for j, stop in enumerate(model.vertices):
            if i >= j or np.count_nonzero(start!=stop)!=1:
                continue
            positions = ";".join(f"{a:.2f},{b:.2f} {c:.2f},{d:.2f}" for (a,b),(c,d) in paths[:,[i,j]])
            same = np.flatnonzero(start == stop)
            color = ("#81ede4" if len(same)==2 and 2 in same and start[2]<0 else "#a1b5fb")
            panel.append(f'<polyline points="{positions.split(";")[0]}" stroke="{color}" '
                         'stroke-width="3.1" fill="none" stroke-linecap="round">'
                         f'<animate attributeName="points" dur="{duration}" repeatCount="indefinite" '
                         f'values="{positions}" keyTimes="{key}"/></polyline>')
    center = run["center"][frames]@view.T*875+[382,317]
    moves = ";".join(f"{x:.2f} {y:.2f}" for x,y in center)
    panel.append('<circle r="4" fill="#ffca8b">'
                 f'<animateTransform attributeName="transform" type="translate" dur="{duration}" '
                 f'repeatCount="indefinite" values="{moves}" keyTimes="{key}"/></circle>')
    for row, (mode,label) in enumerate([("face","Face · preload"),("edge","Edge · capture"),("vertex","Vertex · hold")]):
        y = 163+42*row
        opacity = ";".join("1" if x==mode else ".28" for x in run["mode"][frames])
        panel.append(f'<text x="629" y="{y}" font-size="15" fill="#b9d8f0">{label}'
                     f'<animate attributeName="opacity" dur="{duration}" repeatCount="indefinite" '
                     f'values="{opacity}" keyTimes="{key}" calcMode="discrete"/></text>')
    panel.append("</g></svg>")
    (ROOT/"animation.svg").write_text("\n".join(panel)+"\n")


def main():
    records,data = {},{}
    nominal = Cube()
    scenarios = [
        ("brake",nominal,Setup()),("direct",nominal,Setup(flywheel=False)),
        ("no-unload",nominal,Setup(unload=False)),("tilted",Cube(tilted=True),Setup()),
        ("tilted-component",Cube(tilted=True),Setup(allocation="component")),
        ("tilted-lower-inertia",Cube(tilted=True,wheel_inertia=(.0007,)*3),Setup(edge_duration=.52)),
        ("tilted-lower-inertia-component",Cube(tilted=True,wheel_inertia=(.0007,)*3),
         Setup(edge_duration=.52,allocation="component")),
    ]
    for key,model,setup in scenarios:
        output = transfer(model,setup)
        records[key] = summarize(model,output)
        if key in ("brake","direct","no-unload","tilted"):
            data[key] = display(model,output)
        if key == "brake":
            svg(nominal,output)
    layout = Cube(tilted=True)
    goal = np.array([.59,-.62,.51])
    stress_speed = np.array([320.,-302.,162.])
    records["allocation_stress"] = {
        "target_nm": goal.tolist(), "speed_rad_s": stress_speed.tolist(), "residual_nm": {
            method: float(np.linalg.norm(layout.axes@allocation(
                layout,goal,stress_speed*np.asarray(layout.wheel_inertia),method,False)-goal))
            for method in ("bounded","component")
        }
    }
    impact = falling_cube(nominal)
    records["impact"] = {
        "time_s":impact["event_time"],"impulse_ns":impact["impulse"].tolist(),
        "energy_loss_j":impact["energy_loss"],"minimum_gap_m":float(impact["vertices"][:,:,2].min()),
    }
    data["impact"] = display_impact(nominal,impact)
    (ROOT/"results.json").write_text(json.dumps(records,indent=2)+"\n")
    packed=base64.b64encode(gzip.compress(json.dumps(data,separators=(",",":")).encode(),mtime=0)).decode()
    (ROOT/"web"/"data.js").write_text('window.CUBE = "'+packed+'";\n')


if __name__ == "__main__":
    main()
