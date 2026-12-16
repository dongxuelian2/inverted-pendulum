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
    rotors = run["state"][frames, 10:13]
    wheel_colors = ("#81ede4", "#ffca8b", "#a1b5fb")
    ring_ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    v_pinv = np.linalg.pinv(model.vertices.T)
    half_side = float(np.max(np.abs(model.vertices)))
    wheel_rad = 0.52 * half_side
    for j, wcolor in enumerate(wheel_colors):
        local_axis = np.asarray(model.axes[j], dtype=float)
        local_axis = local_axis / np.linalg.norm(local_axis)
        ref = np.array([1.0, 0.0, 0.0]) if abs(local_axis[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
        t1 = np.cross(local_axis, ref)
        t1 /= np.linalg.norm(t1)
        t2 = np.cross(local_axis, t1)
        local_ring = wheel_rad * (np.outer(np.cos(ring_ang), t1) + np.outer(np.sin(ring_ang), t2))
        ring_vals, spoke_vals = [], []
        for fi, f_idx in enumerate(frames):
            c3 = run["center"][f_idx]
            R_w = (run["vertices"][f_idx] - c3).T @ v_pinv
            w_ring = (local_ring @ R_w.T + c3) @ view.T * 875 + [382, 317]
            ring_vals.append(" ".join(f"{x:.1f},{y:.1f}" for x, y in w_ring))
            th = rotors[fi, j]
            p_a = (c3 + R_w @ (wheel_rad * (np.cos(th) * t1 + np.sin(th) * t2))) @ view.T * 875 + [382, 317]
            p_b = (c3 - R_w @ (wheel_rad * (np.cos(th) * t1 + np.sin(th) * t2))) @ view.T * 875 + [382, 317]
            p_c = (c3 + R_w @ (wheel_rad * (-np.sin(th) * t1 + np.cos(th) * t2))) @ view.T * 875 + [382, 317]
            p_d = (c3 - R_w @ (wheel_rad * (-np.sin(th) * t1 + np.cos(th) * t2))) @ view.T * 875 + [382, 317]
            spoke_vals.append(f"M{p_a[0]:.1f} {p_a[1]:.1f}L{p_b[0]:.1f} {p_b[1]:.1f}M{p_c[0]:.1f} {p_c[1]:.1f}L{p_d[0]:.1f} {p_d[1]:.1f}")
        panel.append(f'<polygon points="{ring_vals[0]}" fill="none" stroke="{wcolor}" stroke-width="1.8" stroke-opacity="0.85">'
                     f'<animate attributeName="points" dur="{duration}" repeatCount="indefinite" values="{";".join(ring_vals)}" keyTimes="{key}"/></polygon>')
        panel.append(f'<path d="{spoke_vals[0]}" fill="none" stroke="{wcolor}" stroke-width="1.2" stroke-opacity="0.68">'
                     f'<animate attributeName="d" dur="{duration}" repeatCount="indefinite" values="{";".join(spoke_vals)}" keyTimes="{key}"/></path>')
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
    bar_vals = ";".join(f"{828.0 * t / times[-1]:.1f}" for t in times)
    panel.append('<rect x="36" y="438" width="828" height="2.5" rx="1.2" fill="#1d3147"/>')
    panel.append('<rect x="36" y="438" width="0" height="2.5" rx="1.2" fill="#81ede4">'
                 f'<animate attributeName="width" dur="{duration}" repeatCount="indefinite" values="{bar_vals}" keyTimes="{key}"/></rect>')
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
