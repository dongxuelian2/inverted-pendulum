"""Replay packaging and localhost-only simulation for numerical laboratories."""

import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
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
    points = project(points[samples], center, radius, azimuth, elevation)
    count = len(samples)
    cycle = time[samples]
    knots = np.r_[cycle, cycle[-1]+.65]/(cycle[-1]+.65)
    timer = ";".join(f"{k:.6f}" for k in knots)
    duration = f'{cycle[-1]+.65:.5f}s'
    lines = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 720 390" role="img">',
        f'<title>{escape(title)}</title><desc>{escape(caption)}</desc>',
        '<rect width="720" height="390" rx="15" fill="#101e2b"/>',
        '<g fill="none" stroke="#284150" opacity=".65">',
    ]
    for k in range(100, 680, 52):
        lines.append(f'<path d="M{k} 77v249"/>')
    for k in range(77, 327, 41):
        lines.append(f'<path d="M65 {k}h590"/>')
    lines.extend(['</g>', '<g font-family="system-ui,sans-serif">',
                  f'<text x="30" y="42" font-size="24" fill="#eef6fb">{escape(title)}</text>',
                  f'<text x="30" y="366" font-size="13" fill="#aabecb">{escape(caption)}</text>'])
    if label:
        lines.append(f'<text x="30" y="85" font-size="13" fill="#aabecb">{escape(label)}</text>')
    lines.append('</g>')

    def motion(attribute, values):
        extended = np.r_[values, values[-1]]
        listing = ";".join(f"{v:.3f}" for v in extended)
        return (f'<animate attributeName="{attribute}" dur="{duration}" repeatCount="indefinite" '
                f'keyTimes="{timer}" values="{listing}"/>')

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
    lines.append('</svg>')
    assert count > 1
    path.write_text("\n".join(lines)+"\n", encoding="utf-8")
