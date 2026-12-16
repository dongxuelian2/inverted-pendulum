"""Export the reproducible beam experiments, gallery animation, and lab data."""

import base64
import gzip
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from experiment import CASES, ROOT, bent_recovery, display, load_seeds, run_case, summarize
from model import Beam


def make_svg(reference, output=ROOT / "animation.svg", title="Elastic-aware swing-up"):
    data = reference["flexible"]
    t = np.asarray(data["t"])
    points = np.asarray(data["p"])
    curves = np.asarray(data["k"])
    count = 78
    frames = np.linspace(0,len(t)-1,count).round().astype(int)
    times = ";".join(f"{a:.5f}" for a in t[frames]/t[frames[-1]])
    duration = f"{t[frames[-1]]:.3f}s"
    points = points[frames, ::2] * [230, -230] + [420, 245]
    colors = ["#72d7e3", "#d7e8ed", "#f6b775"]
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 440" role="img" aria-labelledby="title desc">',
        f'<title id="title">{title}</title>',
        '<desc id="desc">The continuous beam bends during a cart-driven swing-up. Color indicates curvature.</desc>',
        '<rect width="900" height="440" fill="#101c2b" rx="18"/>',
        '<g font-family="system-ui,sans-serif">',
        f'<text x="36" y="51" font-size="28" font-weight="650" fill="#f2f6fc">{title}</text>',
        '<text x="36" y="77" font-size="14" fill="#a9bfd7">Exact-angle continuum model · signed curvature on the beam</text>',
        '<rect x="36" y="100" width="828" height="305" rx="12" fill="#17283c"/>',
        '<path d="M144 245h552" stroke="#536d8a" stroke-width="2"/>',
        '<path d="M420 108v288" stroke="#3e5573" stroke-dasharray="5 8"/>',
    ]
    translations = ";".join(f"{p[0]:.1f} {p[1]:.1f}" for p in points[:, 0])
    svg.append('<g><line x1="0" y1="0" x2="0" y2="-135" stroke="#3e5573" stroke-width="1.2" stroke-dasharray="4 6"/>'
               '<rect x="-22" y="-7" width="44" height="17" rx="4" fill="#8da7c6"/>'
               f'<animateTransform attributeName="transform" type="translate" dur="{duration}" '
               f'values="{translations}" keyTimes="{times}" repeatCount="indefinite"/></g>')
    for section in range(points.shape[1]-1):
        from_curvature = curves[frames, 2*section:2*section+3].mean(axis=1)
        segment = points[:,section:section+2]
        path = ";".join(f"{a:.1f},{b:.1f} {c:.1f},{d:.1f}" for ((a,b),(c,d)) in segment)
        tint = ";".join(colors[int(np.sign(k))+1] if abs(k) > .18 else colors[1] for k in from_curvature)
        svg.append(f'<polyline points="{path.split(";")[0]}" fill="none" stroke="{colors[1]}" '
                   'stroke-width="5.5" stroke-linecap="round">'
                   f'<animate attributeName="points" dur="{duration}" repeatCount="indefinite" '
                   f'values="{path}" keyTimes="{times}"/><animate attributeName="stroke" dur="{duration}" '
                   f'repeatCount="indefinite" values="{tint}" keyTimes="{times}"/></polyline>')
    bar_vals = ";".join(f"{828.0 * a / t[frames[-1]]:.1f}" for a in t[frames])
    svg.append('<text x="630" y="367" font-size="13" fill="#72d7e3">Negative curvature</text>'
               '<text x="630" y="389" font-size="13" fill="#f6b775">Positive curvature</text>'
               '<rect x="36" y="420" width="828" height="2.5" rx="1.2" fill="#1d2e44"/>'
               '<rect x="36" y="420" width="0" height="2.5" rx="1.2" fill="#72d7e3">'
               f'<animate attributeName="width" dur="{duration}" repeatCount="indefinite" values="{bar_vals}" keyTimes="{times}"/></rect></g></svg>')
    output.write_text("\n".join(svg)+"\n")


def main():
    seeds = load_seeds()
    records, replays = {}, {}
    for name in CASES:
        plant, run = run_case(name,seeds=seeds)
        records[name] = summarize(plant,run)
        replays[name] = display(plant,run)
    low_stiffness = .11
    plant, run = run_case("flexible",seeds={**seeds,"flexible":seeds["softer"]},stiffness=low_stiffness)
    records["softer"] = summarize(plant,run)
    records["disturbance"] = {}
    for kick in (.25, .60, 1.2):
        for feedback in (True, False):
            plant, run = run_case("flexible",seeds=seeds,kick=kick,feedback=feedback)
            records["disturbance"][f"{kick:g}-{feedback}"] = summarize(plant,run)
    records["prebent_recovery"] = {}
    for rigidity in (.18, .11):
        for bend in (.45, -.45, .55, -.55):
            beam, run = bent_recovery(seeds, rigidity, bend)
            records["prebent_recovery"][f"{rigidity:g}/{bend:g}"] = summarize(beam, run)
            if rigidity == .18 and bend == .55:
                make_svg({"flexible": display(beam, run)}, output=ROOT / "bent-animation.svg",
                         title="Recovery from a pre-bent beam")
    records["replay_order"] = {}
    for n in (3,4,5,6):
        plant, run = run_case("flexible",seeds=seeds,replay_modes=n)
        records["replay_order"][str(n)] = summarize(plant,run)
    records["fixed_cart_frequencies_hz"] = {
        str(n): Beam(modes=n,quadrature=22).linear_frequency().real.tolist()
        for n in (0,1,2,3,4,6,8)
    }
    (ROOT / "results.json").write_text(json.dumps(records,indent=2)+"\n")
    compressed = gzip.compress(json.dumps(replays,separators=(",",":")).encode(),mtime=0)
    (ROOT / "web" / "data.js").write_text('window.BEAM = "'+base64.b64encode(compressed).decode()+'";\n')
    make_svg(replays)


if __name__ == "__main__":
    main()
