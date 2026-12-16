"""Serialize computed trajectories and render compact SVG previews."""
from __future__ import annotations

import base64
import gzip
import json
from pathlib import Path
from xml.sax.saxutils import escape

import numpy as np

COLORS = ["#44ddcd", "#ffbd77", "#9daaff", "#e592bf", "#7bcafa", "#a7dc83"]


def clean(value):
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, np.ndarray):
        return clean(value.tolist())
    if isinstance(value, dict):
        return {key: clean(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(item) for item in value]
    if isinstance(value, float):
        if not np.isfinite(value):
            raise ValueError("Nonfinite experiment results cannot be published")
        return round(value, 8)
    return value


def export(study, metadata, cases, diagnostics):
    study = Path(study)
    lab = {name: clean(output) for name, output in cases.items()}
    results = {name: outcome["metrics"] for name, outcome in lab.items()}
    (study/"results.json").write_text(json.dumps(
        {"scenarios": results, "verification": clean(diagnostics)}, indent=2)+"\n")
    pack_replay(study, metadata, lab)
    preview(study/"animation.svg", metadata, lab[metadata["preview"]])


def pack_replay(study, metadata, lab):
    index = {"meta": metadata, "paths": {}}
    for case_id, (name, outcome) in enumerate(lab.items()):
        for sample in outcome["frames"]:
            sample[1] = np.round(sample[1], 4).tolist()
            if len(sample) == 4:
                sample[3] = np.round(sample[3], 4).tolist()
        assets = json.dumps(outcome, separators=(",", ":"), ensure_ascii=False).encode()
        encoded = base64.b64encode(gzip.compress(assets, mtime=0)).decode()
        chunks = ",\n".join(json.dumps(encoded[i:i+4096]) for i in range(0, len(encoded), 4096))
        path = f"replay-{case_id}.js"
        (study/"web"/path).write_text(f"window.STUDY_PACKETS['{path}'] = [\n"
                                     + chunks+"\n].join('');\n")
        index["paths"][name] = path
    (study/"web"/"data.js").write_text("window.STUDY_PACKETS = {};\nwindow.STUDY_INDEX = "
                                      +json.dumps(index, indent=2, ensure_ascii=False)+";\n")


def camera(azimuth, elevation):
    ca, sa, ce, se = (np.cos(azimuth), np.sin(azimuth),
                      np.cos(elevation), np.sin(elevation))
    return np.array([[ca, -sa, 0.], [-sa*se, -ca*se, ce]])


def preview(path, meta, output):
    frames = output["frames"]
    time = np.array([f[0] for f in frames])
    sample_count = 73 if meta["title"].startswith("Multi-rod") else 39
    samples = np.searchsorted(time, np.linspace(time[0], time[-1], sample_count))
    frames = [frames[index] for index in samples]
    rotation = camera(*meta["camera"])
    raw = [np.asarray(f[1])@rotation.T for f in frames]
    all_points = np.concatenate(raw)
    lo, hi = np.quantile(all_points, [.0, 1.], axis=0)
    scale = min(570/max(hi[0]-lo[0], .2), 192/max(hi[1]-lo[1], .2))
    mid = (lo+hi)/2
    xy = [np.rint((f-mid)*[scale, -scale]+[330, 137]).astype(int) for f in raw]
    duration = max(3.8, min(time[-1]-time[0], 10.))
    rods = output.get("rod_count", meta.get("pairs", 0))
    particles = output.get("particle_count", 0)
    cable = output.get("cable_segments", 0)

    def path_data(points, start, stop):
        return "".join(f"M{x} {y}l{u-x} {v-y}" for (x, y), (u, v)
                       in zip(points[start:stop:2], points[start+1:stop:2]))

    def animated(tag, attr, values, extra=""):
        if attr == "transform":
            translations = [value[10:-1] for value in values]
            return (f'<{tag} transform="{values[0]}" {extra}>'
                    f'<animateTransform attributeName="transform" type="translate"'
                    f' dur="{duration:.3f}s" repeatCount="indefinite"'
                    f' values="{";".join(translations)};{translations[-1]}"/>'
                    f'</{tag}>')
        return (f'<{tag} {attr}="{values[0]}" {extra}>'
                f'<animate attributeName="{attr}" dur="{duration:.3f}s" repeatCount="indefinite"'
                f' values="{";".join(values)};{values[-1]}"/>'
                f'</{tag}>')

    lower_title = meta["title"].lower()
    is_floating = "floating" in lower_title
    is_hopping = "hopping" in lower_title
    is_modular = "modular" in lower_title

    groups = []
    start = 2*rods+particles
    if output.get("sphere"):
        start = 7

    # Subtle flat water surface fill beneath the animated sea mesh (floating platform)
    if is_floating and start + 224 <= len(xy[0]):
        perimeter_idx = (
            [0, 2, 4, 6, 8, 10, 12, 13]
            + [112 + 16*r + 15 for r in range(7)]
            + [111, 109, 107, 105, 103, 101, 99, 98]
            + [112 + 16*r + 1 for r in range(6, -1, -1)]
        )
        water_vals = [
            "M" + "L".join(f"{frame[start + idx][0]} {frame[start + idx][1]}" for idx in perimeter_idx) + "Z"
            for frame in xy
        ]
        groups.append(animated("path", "d", water_vals, 'fill="#1c4e63" fill-opacity="0.28" stroke="none"'))

    # Subtle dark-slate ground fill under the tiered landing platforms (hopping leg)
    if is_hopping and start + 2 <= len(xy[0]):
        slab_paths = []
        pts0 = xy[0]
        for k in range(start, len(pts0), 2):
            (x0, y0), (x1, y1) = pts0[k], pts0[k + 1]
            slab_paths.append(f"M{x0} {y0}L{x1} {y1}L{x1} 236L{x0} 236Z")
        groups.append(f'<path d="{"".join(slab_paths)}" fill="#182a3b" fill-opacity="0.7" stroke="none"/>')

    if start+1 < len(xy[0]) and not particles:
        underlay = [path_data(frame, start, len(frame)) for frame in xy]
        if len(set(underlay)) == 1:
            groups.append(f'<path d="{underlay[0]}" stroke="#31596b" stroke-width="1"/>')
        else:
            groups.append(animated("path", "d", underlay,
                                   'stroke="#31596b" stroke-width="1"'))

    if is_modular and rods >= 8:
        # 2-color semantic split: base/primary module (#44ddcd) vs upper docking module (#ffbd77)
        for selected, color in (([0, 1, 5, 7], "#44ddcd"), ([2, 3, 4, 6, 8], "#ffbd77")):
            selected = [i for i in selected if i < rods]
            values = ["".join(path_data(f, i*2, 2*i+2) for i in selected) for f in xy]
            groups.append(animated("path", "d", values, f'stroke="{color}" stroke-width="4"'))
    else:
        for channel, color in enumerate(COLORS):
            selected = [i for i in range(cable, rods) if i % len(COLORS) == channel]
            if not selected:
                continue
            values = ["".join(path_data(f, i*2, 2*i+2) for i in selected) for f in xy]
            groups.append(animated("path", "d", values, f'stroke="{color}" stroke-width="4"'))
    for i in range(cable):
        values = [path_data(f, i*2, 2*i+2) for f in xy]
        tension = np.array([f[3][i] for f in frames])
        factor = np.clip((tension-25)/110, 0, 1)
        colors = [f"#{int(68+185*x):02x}{int(220-64*x):02x}{int(205-120*x):02x}"
                  for x in factor]
        path_animation = animated("path", "d", values, f'stroke="{colors[0]}" stroke-width="2.5"')
        color_animation = (f'<animate attributeName="stroke" dur="{duration:.3f}s"'
                           f' repeatCount="indefinite" values="{";".join(colors)};{colors[-1]}"/>')
        groups.append(path_animation.replace("</path>", color_animation+"</path>"))
    if particles:
        for i in range(particles):
            values = [f"translate({x} {y})" for x, y in (f[2*rods+i] for f in xy)]
            groups.append(animated("circle", "transform", values,
                                   f'r="{max(2, round(.023*scale))}" fill="{COLORS[i%len(COLORS)]}"'))
    if output.get("sphere"):
        rad = round(.235*scale)
        center = [f"translate({x} {y})" for x, y in (f[0] for f in xy)]
        groups.insert(1, animated("circle", "transform", center,
                                  f'r="{rad}" fill="#26495d" stroke="#8cacbf" stroke-width="2"'))
        for i in (4, 5, 6):
            values = [f"M{f[0][0]} {f[0][1]}L{f[i][0]} {f[i][1]}" for f in xy]
            groups.append(animated("path", "d", values, 'stroke="#6992ac" stroke-width="1"'))
    # A single playhead makes loop boundaries visible even in quasi-static trials.
    groups.append(animated("path", "d", [f"M28 263h{round(w)}" for w in np.linspace(0, 605, sample_count)],
                           'stroke="#44ddcd" stroke-width="2"'))
    title = escape(meta["title"])
    cue_map = (
        ("floating", "buoyant wave support"),
        ("hopping", "flight and stance"),
        ("modular", "split and dock"),
        ("multi-rod", "alternating throw and catch"),
        ("networked", "ring disturbance recovery"),
        ("spherical-wheel", "curved terrain balance"),
        ("tightrope", "elastic cable balance"),
    )
    cue = next((text for key, text in cue_map if key in lower_title), "")
    scenario_text = f"{meta['preview']} · {cue}" if cue else meta["preview"]
    scenario = escape(scenario_text)
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 660 278" role="img">'
           f'<title>{title} — {scenario}</title><rect width="660" height="278" rx="15" fill="#101c29"/>'
           '<path d="M28 263H633M28 34H633" stroke="#304759"/>'
           f'<text x="28" y="24" fill="#e7f2fb" font-family="system-ui,sans-serif" font-size="13">'
           f'{title}</text><text x="28" y="248" fill="#a4b8ca" font-family="system-ui,sans-serif" '
           f'font-size="11">{scenario}</text><g fill="none" stroke-linecap="round">'
           + "".join(groups)+"</g></svg>\n")
    if len(svg.encode()) > 180_000:
        raise ValueError(f"Preview exceeds 180 kB: {path}")
    Path(path).write_text(svg)
