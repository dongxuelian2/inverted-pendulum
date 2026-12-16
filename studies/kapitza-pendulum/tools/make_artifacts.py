"""Generate study figures and offline lab data from nonlinear simulations."""

import base64
import gzip
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control import Scenario
from experiment import ROOT, run_grid


def animation(runs):
    content = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 395" role="img" '
               'aria-labelledby="title desc">',
               '<title id="title">Simultaneous Kapitza stabilization</title>',
               '<desc id="desc">Nonlinear simulations for one, two and three links. '
               'The selected waveform stabilizes all three systems after the same kick.</desc>',
               '<rect width="960" height="395" fill="#101c2b" rx="18"/>',
               '<g font-family="system-ui,sans-serif">',
               '<text x="36" y="52" font-size="28" font-weight="650" fill="#f5f5ff">Vibrational stabilization</text>',
               '<text x="36" y="80" font-size="14" fill="#a2b4cc">Common waveform · angular-velocity kick at 3.7 s</text>']
    for n, color in enumerate(("#7ce1e1", "#fbc07e", "#9baaf9"), 1):
        origin = 180 + (n-1)*300
        run = runs[f"optimized-{n}-stable"]
        points = np.array(run["points"])[::2]
        content.extend([
            f'<rect x="{origin-140}" y="107" width="280" height="248" rx="12" fill="#17283c"/>',
            f'<path d="M {origin} 130 V 307" stroke="#526783" stroke-dasharray="4 7"/>',
            f'<path d="M {origin-24} 278 V 302 M {origin-28} 283 L {origin-24} 278 L {origin-20} 283 M {origin-28} 297 L {origin-24} 302 L {origin-20} 297" fill="none" stroke="#94a3b8" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"/>',
            f'<text x="{origin-118}" y="332" font-size="15" fill="{color}">{n} LINK{"S" if n > 1 else ""}</text>',
        ])
        mapped = np.array([origin, 290]) + points * np.array([190, -190])
        values = ";".join(" ".join(f"{x:.2f},{y:.2f}" for x, y in row) for row in mapped)
        content.append(f'<polyline points="{values.split(";")[0]}" stroke="{color}" stroke-width="5" '
                       'stroke-linecap="round" stroke-linejoin="round" fill="none">'
                       f'<animate attributeName="points" dur="10s" repeatCount="indefinite" values="{values}"/></polyline>')
        for col in range(n+1):
            moves = ";".join(f"{x:.2f} {y:.2f}" for x, y in mapped[:, col])
            content.append(f'<circle cx="0" cy="0" r="{6 if col else 8}" fill="{color}">'
                           f'<animateTransform attributeName="transform" type="translate" dur="10s" '
                           f'repeatCount="indefinite" values="{moves}"/></circle>')
    content.extend([
        '<rect x="40" y="372" width="880" height="2.5" rx="1.2" fill="#1d2e44"/>',
        '<rect x="40" y="372" width="0" height="2.5" rx="1.2" fill="#7ce1e1">'
        '<animate attributeName="width" dur="10s" repeatCount="indefinite" values="0;880"/></rect>',
        '<line x1="365.6" y1="368" x2="365.6" y2="378" stroke="#94a3b8" stroke-width="1.2"/>',
        '<text x="372" y="379" font-size="11" fill="#94a3b8">3.7 s kick</text>',
    ])
    content.append('</g></svg>')
    (ROOT / "animation.svg").write_text("\n".join(content) + "\n")


def phase_figure(phase, data):
    frequency = phase["frequency"]
    amplitude = np.array(phase["amplitude"])*1000
    values = np.array(phase["growth"]).T
    fig, ax = plt.subplots(figsize=(8.7, 4.7), layout="constrained")
    fig.patch.set_facecolor("#101c2b")
    ax.set_facecolor("#101c2b")
    mesh = ax.contourf(frequency, amplitude, values, [-.5, 0, 1, 3, 6, 12, 50, 100],
                       colors=["#72d9c3", "#cdbe8d", "#dca372", "#ce785b", "#a64e50", "#733448", "#542d49"])
    ax.contour(frequency, amplitude, np.array(phase["averaged"]).T, levels=[.5],
               colors=["#ecedff"], linestyles="--", linewidths=1.4)
    wave = data["waveforms"]["optimized"]
    ax.scatter(wave["frequency"], 1000*wave["amplitude"], marker="*", c="#101c2b",
               s=155, edgecolors="#fff")
    ax.set(xlabel="Excitation frequency (Hz)", ylabel="Fundamental amplitude (mm)",
           title="Worst Floquet growth across six modes    ·    dashed: averaged threshold")
    ax.tick_params(colors="#c6d7e8")
    for item in (ax.xaxis.label, ax.yaxis.label, ax.title):
        item.set_color("#eaf1fb")
    cb = fig.colorbar(mesh, ax=ax, label="Growth rate (1/s)")
    cb.ax.tick_params(colors="#c6d7e8")
    cb.ax.yaxis.label.set_color("#eaf1fb")
    target = ROOT / "phase-map.svg"
    with matplotlib.rc_context({"svg.fonttype": "none", "svg.hashsalt": "kapitza"}):
        fig.savefig(target, metadata={"Date": None})
    target.write_text("\n".join(line.rstrip() for line in target.read_text().splitlines()) + "\n")
    plt.close(fig)


if __name__ == "__main__":
    data, runs, phase = run_grid()
    (ROOT / "results.json").write_text(json.dumps(data, indent=2) + "\n")
    payload = json.dumps({
        "waveforms": data["waveforms"], "runs": runs,
        "defaults": {"angle": Scenario.angle, "kick": Scenario.kick},
    }, separators=(",", ":")).encode()
    packed = base64.b64encode(gzip.compress(payload, mtime=0)).decode()
    (ROOT / "web" / "data.js").write_text('window.KAPITZA = "' + packed + '";\n')
    animation(runs)
    phase_figure(phase, data)
