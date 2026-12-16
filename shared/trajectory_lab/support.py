"""Replay packaging and localhost-only simulation for numerical laboratories."""

import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import re
from urllib.parse import parse_qsl, urlsplit
import json

import numpy as np

PALETTE = ("#71d6cb", "#ffbd77", "#a8b9ff", "#ef8db4", "#d9e8a6", "#e2edf4")


def indices(time, count=125):
    return np.unique(np.linspace(0, len(time)-1, count).astype(int))


def payload(time, points, traces, edges, markers, center, radius, floor):
    keep = indices(time)
    return {"t": np.round(time[keep], 5).tolist(),
            "frames": [{"p": np.round(points[i], 5).tolist()} for i in keep],
            "traces": [{"label": label, "color": PALETTE[k % len(PALETTE)],
                        "values": np.round(np.asarray(values)[keep], 6).tolist(), "digits": digits}
                       for k, (label, values, digits) in enumerate(traces)],
            "edges": edges, "markers": markers, "center": center,
            "radius": radius, "floor": floor}


def save_web(study, configuration, data):
    out = study / "web" / "data.js"
    out.write_text("const config = "+json.dumps(configuration | {"data": data},
                                               separators=(",", ":"), allow_nan=False)+";\n",
                   encoding="utf-8")


def serve(study, simulate):
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8040)
    args = parser.parse_args()
    root = study.parent.parent

    class Handler(SimpleHTTPRequestHandler):
        def do_GET(self):
            request = urlsplit(self.path)
            if request.path == "/simulate":
                try:
                    params = dict(parse_qsl(request.query, max_num_fields=10))
                    data = json.dumps(simulate(params), allow_nan=False).encode("utf-8")
                except (RuntimeError, KeyError, ValueError, OverflowError) as error:
                    self.send_error(400, explain=str(error))
                    return
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if request.path == "/":
                self.send_response(302)
                self.send_header("Location", f"/studies/{study.name}/web/index.html")
                self.end_headers()
                return
            super().do_GET()

    server = ThreadingHTTPServer(("127.0.0.1", args.port), partial(Handler, directory=root))
    print(f"http://127.0.0.1:{args.port}/", flush=True)
    with server:
        server.serve_forever()


def project(points, center, radius, azimuth=-1.2, elevation=.26):
    eye = np.array([np.cos(elevation)*np.cos(azimuth),
                    np.cos(elevation)*np.sin(azimuth), np.sin(elevation)])
    right = np.cross([0., 0., 1.], eye)
    right /= np.linalg.norm(right)
    up = np.cross(eye, right)
    rel = (points-np.asarray(center))/radius
    depth = 2.5-rel@eye
    return np.stack([360+440*(rel@right)/depth, 201-440*(rel@up)/depth], axis=-1)


def svg(path, time, points, edges, markers, title, caption, center, radius,
        azimuth=-1.2, elevation=.26, label=None, strokes=None):
    from xml.sax.saxutils import escape
    samples = indices(time, 105)
    raw_3d = np.asarray(points[samples], dtype=float)
    raw_2d = project(raw_3d, center, radius, azimuth, elevation)
    count = len(samples)

    lower_title = title.lower()
    is_fluid = "fluid" in lower_title or "slosh" in lower_title
    is_serial = "serial" in lower_title
    is_unhinged = "unhinged" in lower_title
    is_double_spherical = "double spherical" in lower_title
    is_tensegrity = "tensegrity" in lower_title
    is_aerial = "aerial" in lower_title

    # Safe stage bounds keeping title (y<=88), caption (y>=348), and sloshing inset (x>=525) clear.
    x_min, x_max = (40.0, 505.0) if is_fluid else (62.0, 658.0)
    y_min, y_max = 94.0, 336.0
    p_min = raw_2d.reshape(-1, 2).min(axis=0)
    p_max = raw_2d.reshape(-1, 2).max(axis=0)
    span = np.maximum(p_max - p_min, 1e-6)
    fit = min(1.15, (x_max - x_min) / span[0], (y_max - y_min) / span[1])
    src_mid = 0.5 * (p_min + p_max)
    dst_mid = np.array([0.5 * (x_min + x_max), 0.5 * (y_min + y_max)])

    def fit_2d(pts):
        return (pts - src_mid) * fit + dst_mid

    points = fit_2d(raw_2d)

    cycle = time[samples]
    knots = np.r_[cycle, cycle[-1]+.65]/(cycle[-1]+.65)
    timer = ";".join(f"{k:.6f}" for k in knots)
    duration = f'{cycle[-1]+.65:.5f}s'

    clean_caption = re.sub(r"\s{2,}", " · ", caption)
    clean_label = re.sub(r"\s{2,}", " · ", label) if label else None

    lines = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 720 390" role="img">',
        f'<title>{escape(title)}</title><desc>{escape(clean_caption)}</desc>',
        '<rect width="720" height="390" rx="15" fill="#101e2b"/>',
    ]

    # Minimal structural spatial anchors replacing flat 2D wallpaper grid
    if is_serial or is_unhinged:
        lines.append('<g fill="none" stroke="#2c4657" stroke-width="1" stroke-dasharray="3 5" opacity=".75">')
        base_indices = (0, 5) if is_serial and raw_3d.shape[1] >= 6 else (0, 2) if is_unhinged else (0,)
        z_hi = float(raw_3d[:, :, 2].max())
        z_lo = float(raw_3d[:, :, 2].min())
        for bi in base_indices:
            if bi < raw_3d.shape[1]:
                bx, by = float(raw_3d[0, bi, 0]), float(raw_3d[0, bi, 1])
                seg = fit_2d(project(np.array([[bx, by, z_lo], [bx, by, z_hi]]), center, radius, azimuth, elevation))
                lines.append(f'<path d="M{seg[0,0]:.1f} {seg[0,1]:.1f}L{seg[1,0]:.1f} {seg[1,1]:.1f}"/>')
        lines.append('</g>')
    elif is_double_spherical or is_tensegrity or is_aerial:
        z_floor = float(raw_3d[:, :, 2].min()) - (0.02 if is_tensegrity else 0.04)
        gx0 = float(np.percentile(raw_3d[:, :, 0], 5)) - 0.15 * radius
        gx1 = float(np.percentile(raw_3d[:, :, 0], 95)) + 0.15 * radius
        gy0 = float(np.percentile(raw_3d[:, :, 1], 5)) - 0.15 * radius
        gy1 = float(np.percentile(raw_3d[:, :, 1], 95)) + 0.15 * radius
        lines.append('<g fill="none" stroke="#243a49" stroke-width="0.9" opacity=".6">')
        for u in np.linspace(gx0, gx1, 5):
            seg = fit_2d(project(np.array([[u, gy0, z_floor], [u, gy1, z_floor]]), center, radius, azimuth, elevation))
            lines.append(f'<path d="M{seg[0,0]:.1f} {seg[0,1]:.1f}L{seg[1,0]:.1f} {seg[1,1]:.1f}"/>')
        for v in np.linspace(gy0, gy1, 5):
            seg = fit_2d(project(np.array([[gx0, v, z_floor], [gx1, v, z_floor]]), center, radius, azimuth, elevation))
            lines.append(f'<path d="M{seg[0,0]:.1f} {seg[0,1]:.1f}L{seg[1,0]:.1f} {seg[1,1]:.1f}"/>')
        lines.append('</g>')

    lines.extend(['<g font-family="system-ui,sans-serif">',
                  f'<text x="30" y="42" font-size="24" fill="#eef6fb">{escape(title)}</text>',
                  f'<text x="30" y="364" font-size="13" fill="#aabecb">{escape(clean_caption)}</text>'])
    if clean_label:
        lines.append(f'<text x="30" y="74" font-size="13" fill="#aabecb">{escape(clean_label)}</text>')
    lines.append('</g>')

    def motion(attribute, values):
        extended = np.r_[values, values[-1]]
        listing = ";".join(f"{v:.3f}" for v in extended)
        return (f'<animate attributeName="{attribute}" dur="{duration}" repeatCount="indefinite" '
                f'keyTimes="{timer}" values="{listing}"/>')

    # Vertical plumb drop for double spherical pendulum so 3D spatial tilt reads immediately
    if is_double_spherical and raw_3d.shape[1] >= 3:
        z_floor = float(raw_3d[:, :, 2].min()) - 0.04
        tip_3d = raw_3d[:, 2, :]
        floor_3d = np.c_[tip_3d[:, 0], tip_3d[:, 1], np.full(count, z_floor)]
        tip_2d = fit_2d(project(tip_3d, center, radius, azimuth, elevation))
        flr_2d = fit_2d(project(floor_3d, center, radius, azimuth, elevation))
        lines.append(f'<line x1="{tip_2d[0,0]:.3f}" y1="{tip_2d[0,1]:.3f}" x2="{flr_2d[0,0]:.3f}" y2="{flr_2d[0,1]:.3f}" '
                     'stroke="#64748b" stroke-width="1.2" stroke-dasharray="3 4" opacity=".8">')
        lines.extend([motion("x1", tip_2d[:, 0]), motion("y1", tip_2d[:, 1]),
                      motion("x2", flr_2d[:, 0]), motion("y2", flr_2d[:, 1]), '</line>'])
        lines.extend([f'<circle cx="{flr_2d[0,0]:.3f}" cy="{flr_2d[0,1]:.3f}" r="2.8" fill="#64748b" opacity=".8">',
                      motion("cx", flr_2d[:, 0]), motion("cy", flr_2d[:, 1]), '</circle>'])

    for edge_index, (a, b, color, width) in enumerate(edges):
        values = np.c_[points[:, a], points[:, b]]
        names = ("x1", "y1", "x2", "y2")
        initial = " ".join(f'{name}="{value:.3f}"' for name, value in zip(names, values[0]))
        lines.append(f'<line {initial} stroke="{color}" stroke-width="{width}" stroke-linecap="round">')
        lines.extend(motion(name, values[:, i]) for i, name in enumerate(names)
                     if np.ptp(values[:, i]) > 1e-5)
        if strokes is not None and edge_index in strokes:
            lines.append(motion("stroke-width", np.asarray(strokes[edge_index])[samples]))
        lines.append('</line>')
    for i, color, width in markers:
        lines.extend([f'<circle cx="{points[0,i,0]:.3f}" cy="{points[0,i,1]:.3f}" r="{width}" fill="{color}">',
                      motion("cx", points[:, i, 0]), motion("cy", points[:, i, 1]), '</circle>'])

    # Subtle bottom playback progress bar matching study_visualization
    bar_vals = ";".join(f"{660.0 * k / max(count - 1, 1):.1f}" for k in range(count))
    bar_vals += f";660.0"
    lines.append('<rect x="30" y="378" width="660" height="2" rx="1" fill="#223646"/>')
    lines.append('<rect x="30" y="378" width="0" height="2" rx="1" fill="#71d6cb">'
                 f'<animate attributeName="width" dur="{duration}" repeatCount="indefinite" '
                 f'keyTimes="{timer}" values="{bar_vals}"/></rect>')

    lines.append('</svg>')
    assert count > 1
    path.write_text("\n".join(lines)+"\n", encoding="utf-8")
