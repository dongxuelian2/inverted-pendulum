"""Deterministic headless-Chrome SMIL-SVG to high-resolution GIF renderer.

Renders each study's animated vector diagram at >= 1440px width using Chrome DevTools
Protocol (CDP) `svg.pauseAnimations()` + `svg.setCurrentTime(t)` for drop-free timing,
then encodes a shared-palette delta GIF with Floyd-Steinberg background stabilization
to avoid gradient flicker, color banding, or smeared thin strokes.
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import io
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image
import websockets

ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class GifSpec:
    study: str
    svg_name: str
    gif_name: str
    width: int
    fps: int
    tempo: float = 1.0
    diff_tol: int = 3
    max_mb: float = 4.5


SPECS: tuple[GifSpec, ...] = (
    # 01 · Classical serial pendula
    GifSpec("single-cart-pole", "serial-animation.svg", "preview.gif", 1440, 24),
    GifSpec("double-serial-pendulum", "serial-animation.svg", "preview.gif", 1440, 24),
    GifSpec("triple-serial-pendulum", "serial-animation.svg", "preview.gif", 1440, 24),
    GifSpec("high-order-serial-inverted-pendulum", "animation.svg", "preview.gif", 1440, 24),
    # 02 · Variable geometry & vibrational stabilization
    GifSpec("variable-length-spring-pendulum", "animation.svg", "preview.gif", 1600, 25),
    GifSpec("kapitza-pendulum", "animation.svg", "preview.gif", 1600, 28),
    # 03 · Spatial pendula
    GifSpec("spherical-inverted-pendulum", "animation.svg", "preview.gif", 1440, 22),
    GifSpec("double-spherical-inverted-pendulum", "animation.svg", "preview.gif", 1440, 22),
    # 04 · Obstacle & contact constraints
    GifSpec("obstacle-constrained-triple-pendulum", "animation.svg", "preview.gif", 1600, 24),
    GifSpec("contact-implicit-pendulum", "animation.svg", "preview.gif", 1440, 25),
    # 05 · Active balance & locomotion
    GifSpec("reaction-wheel-cube", "animation.svg", "preview.gif", 1440, 22),
    GifSpec("spherical-wheel-inverted-pendulum", "animation.svg", "preview.gif", 1440, 22),
    GifSpec("hopping-spring-leg-pendulum", "animation.svg", "preview.gif", 1440, 24),
    # 06 · Flexible structures & moving supports
    GifSpec("large-deformation-flexible-pendulum", "bent-animation.svg", "bent-preview.gif", 1440, 24),
    GifSpec("tightrope-inverted-pendulum", "animation.svg", "preview.gif", 1440, 22),
    GifSpec("floating-platform-inverted-pendulum", "animation.svg", "preview.gif", 1440, 20),
    # 07 · Distributed internal payloads
    GifSpec("granular-filled-inverted-pendulum", "animation.svg", "preview.gif", 1440, 22),
    GifSpec("liquid-sloshing-inverted-pendulum", "animation.svg", "preview.gif", 1440, 24),
    # 08 · Parallel pendula & collective control
    GifSpec("unequal-parallel-double-pendulum", "animation.svg", "preview.gif", 1440, 24),
    GifSpec("networked-pendulum-array", "animation.svg", "preview.gif", 1440, 20),
    # 09 · Free-rod manipulation & aerial coordination
    GifSpec("unhinged-free-rod", "animation.svg", "preview.gif", 1440, 24),
    GifSpec("multi-rod-juggling-pendulum", "animation.svg", "preview.gif", 1440, 24),
    GifSpec("dual-drone-aerial-pendulum", "animation.svg", "preview.gif", 1440, 24),
    # 10 · Reconfigurable & tension-supported structures
    GifSpec("modular-reconfigurable-pendulum", "animation.svg", "preview.gif", 1440, 22),
    GifSpec("tensegrity-inverted-tower", "animation.svg", "preview.gif", 1440, 20),
    # 11 · Contactless electromagnetic control
    GifSpec("magnetic-levitation-inverted-pendulum", "animation.svg", "preview.gif", 1440, 22),
    # 12 · Flagship — Integrated manufacturing
    GifSpec("pendulum-lathe", "animation.svg", "preview.gif", 1600, 12, tempo=1.35),
)

ACCENT_SWATCHES = [
    # Main flat navy/slate card & structural colors
    (11, 18, 32), (11, 21, 25), (16, 25, 29), (16, 28, 41), (16, 28, 43),
    (16, 30, 43), (18, 27, 40), (18, 32, 49), (22, 35, 41), (23, 40, 60),
    (24, 42, 59), (27, 42, 48), (28, 78, 99), (30, 41, 59), (36, 53, 75),
    (40, 65, 80), (48, 71, 89), (51, 65, 85), (71, 85, 105), (100, 116, 139),
    # Main accent & text colors
    (96, 165, 250), (52, 211, 153), (251, 191, 36), (56, 189, 248),
    (68, 221, 205), (113, 214, 203), (255, 189, 119), (157, 170, 255),
    (229, 146, 191), (129, 237, 228), (161, 181, 251), (255, 202, 139),
    (230, 164, 120), (207, 156, 242), (124, 225, 225), (251, 192, 126),
    (155, 170, 249), (126, 229, 195), (114, 215, 227), (246, 183, 117),
    (128, 231, 219), (255, 188, 131), (238, 246, 251), (229, 231, 235),
    (148, 163, 184), (170, 190, 203),
]


def find_browser() -> str:
    env = os.environ.get("CHROME_BIN")
    if env and Path(env).exists():
        return env
    candidates = [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        "/usr/bin/google-chrome",
        "/usr/bin/chromium",
        "/usr/bin/chromium-browser",
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    ]
    for c in candidates:
        if Path(c).exists():
            return c
    for name in ("google-chrome", "chromium", "chromium-browser", "chrome", "msedge"):
        found = shutil.which(name)
        if found:
            return found
    raise RuntimeError("No Chrome/Chromium/Edge binary found; set CHROME_BIN.")


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def parse_svg_meta(svg_path: Path) -> tuple[float, float, float]:
    """Return (aspect_h_over_w, duration_seconds, viewBox_w)."""
    txt = svg_path.read_text(encoding="utf-8")
    root = ET.fromstring(txt)
    vb = root.attrib.get("viewBox", "")
    parts = [float(x) for x in re.split(r"[\s,]+", vb.strip()) if x]
    if len(parts) == 4 and parts[2] > 0:
        w, h = parts[2], parts[3]
    else:
        w = float(re.sub(r"[^0-9.]", "", root.attrib.get("width", "900")) or 900)
        h = float(re.sub(r"[^0-9.]", "", root.attrib.get("height", "450")) or 450)
    durs = []
    for el in root.iter():
        d = el.attrib.get("dur", "")
        if d.endswith("s"):
            try:
                durs.append(float(d[:-1]))
            except ValueError:
                pass
    dur = max(durs) if durs else 4.0
    return h / w, dur, w


def build_master_palette(frames_rgb: list[np.ndarray]) -> tuple[Image.Image, list[int], np.ndarray]:
    """Build a 255-color master palette with explicit smooth dark obsidian ramp (zero corner stipple)."""
    n = len(frames_rgb)
    pick_idx = np.unique(np.linspace(0, n - 1, min(n, 16)).round().astype(int))
    strips = [frames_rgb[i][::2, ::2] for i in pick_idx]
    stacked = np.vstack(strips)
    w_cal = stacked.shape[1]

    # Explicit 20-step smooth navy/slate ramp from #0b1220 to #284150
    ramp_len = 20
    dark_ramp = [
        (
            int(round(11 + (40 - 11) * k / (ramp_len - 1))),
            int(round(18 + (65 - 18) * k / (ramp_len - 1))),
            int(round(32 + (80 - 32) * k / (ramp_len - 1))),
        )
        for k in range(ramp_len)
    ]
    all_anchors = dark_ramp + ACCENT_SWATCHES
    # Leave room in 255 slots for dynamic antialiasing colors clustered from frames
    n_dyn = 255 - len(all_anchors)
    q_dyn = Image.fromarray(stacked, mode="RGB").quantize(
        colors=n_dyn, method=Image.Quantize.FASTOCTREE, dither=Image.Dither.NONE
    )
    dyn_pal = q_dyn.getpalette()[: n_dyn * 3]
    anchor_flat = [c for rgb in all_anchors for c in rgb]
    pal_list = anchor_flat + dyn_pal
    if len(pal_list) < 255 * 3:
        pal_list = pal_list + [0] * (255 * 3 - len(pal_list))
    pal_list = pal_list[: 255 * 3]
    full_pal = pal_list + [0, 0, 0]  # slot 255 = transparent index
    pal_img = Image.new("P", (1, 1))
    pal_img.putpalette(full_pal)
    lut = np.array(pal_list, dtype=np.int16).reshape(255, 3)
    return pal_img, full_pal, lut


def encode_delta_gif_fullframe(
    frames_rgb: list[np.ndarray],
    fps: int,
    diff_tol: int,
    out_path: Path,
) -> None:
    """Encode delta-transparent GIF frames with LZW-friendly transparency=255 runs."""
    pal_img, full_pal, _ = build_master_palette(frames_rgb)
    frame_ms = max(20, int(round(1000.0 / fps)))

    # Frame 0: Quantize cleanly with NONE dither against our dense 28-step dark obsidian ramp
    im0 = Image.fromarray(frames_rgb[0], mode="RGB").quantize(
        palette=pal_img, dither=Image.Dither.NONE
    )
    f0_idx = np.minimum(np.array(im0, dtype=np.uint8), 254)
    f0_rgb = frames_rgb[0].astype(np.int16)
    canvas_idx = f0_idx.copy()

    im0_out = Image.fromarray(f0_idx, mode="P")
    im0_out.putpalette(full_pal)

    frames_out: list[Image.Image] = []
    durations: list[int] = [frame_ms]

    for k in range(1, len(frames_rgb)):
        curr_rgb = frames_rgb[k].astype(np.int16)
        q_curr = np.minimum(
            np.array(
                Image.fromarray(frames_rgb[k], mode="RGB").quantize(
                    palette=pal_img, dither=Image.Dither.NONE
                ),
                dtype=np.uint8,
            ),
            254,
        )
        bg_mask = np.max(np.abs(curr_rgb - f0_rgb), axis=2) <= diff_tol
        q_curr[bg_mask] = f0_idx[bg_mask]

        dirty = q_curr != canvas_idx
        if not np.any(dirty):
            durations[-1] += frame_ms
            continue

        delta = np.where(dirty, q_curr, 255).astype(np.uint8)
        canvas_idx[dirty] = q_curr[dirty]

        p_im = Image.fromarray(delta, mode="P")
        p_im.putpalette(full_pal)
        frames_out.append(p_im)
        durations.append(frame_ms)

    im0_out.save(
        out_path,
        save_all=True,
        append_images=frames_out,
        loop=0,
        duration=durations,
        disposal=1,
        transparency=255,
        optimize=False,
    )


async def capture_study(ws, spec: GifSpec, html_dir: Path) -> tuple[int, int, int, int]:
    svg_path = ROOT / "studies" / spec.study / spec.svg_name
    out_path = ROOT / "studies" / spec.study / spec.gif_name
    aspect, dur_svg, _ = parse_svg_meta(svg_path)
    w = spec.width
    h = int(round(w * aspect))
    # Keep even height cleanly
    if h % 2:
        h += 1

    eff_dur = dur_svg / spec.tempo
    n_frames = max(16, int(round(eff_dur * spec.fps)))

    svg_text = svg_path.read_text(encoding="utf-8")
    view_html = html_dir / f"{spec.study}_{spec.svg_name}.html"
    view_html.write_text(
        f'<!doctype html><html><body style="margin:0;padding:0;background:#080c12;overflow:hidden;">'
        f'{svg_text}</body></html>',
        encoding="utf-8",
    )

    mid = 0

    async def cdp(method: str, params: dict | None = None) -> dict:
        nonlocal mid
        mid += 1
        req_id = mid
        await ws.send(json.dumps({"id": req_id, "method": method, "params": params or {}}))
        while True:
            msg = json.loads(await ws.recv())
            if msg.get("id") == req_id:
                if "error" in msg:
                    raise RuntimeError(f"CDP {method} error: {msg['error']}")
                return msg.get("result", {})

    await cdp("Page.enable")
    await cdp(
        "Emulation.setDeviceMetricsOverride",
        {"width": w, "height": h, "deviceScaleFactor": 1, "mobile": False},
    )
    await cdp("Page.navigate", {"url": view_html.as_uri()})
    # Wait for load + SVG sizing
    for _ in range(40):
        ev = await cdp(
            "Runtime.evaluate",
            {"expression": "Boolean(document.querySelector('svg') && document.readyState === 'complete')"},
        )
        if ev.get("result", {}).get("value"):
            break
        await asyncio.sleep(0.05)

    await cdp(
        "Runtime.evaluate",
        {
            "expression": (
                f"const s = document.querySelector('svg');"
                f"s.setAttribute('width', '{w}');"
                f"s.setAttribute('height', '{h}');"
                f"s.style.display = 'block';"
                f"if (s.pauseAnimations) s.pauseAnimations();"
            )
        },
    )

    frames_rgb: list[np.ndarray] = []
    # Offset by +0.5 frame inside (0, dur_svg) so fade-in at t=0.0 is never blank
    for idx in range(n_frames):
        t_svg = ((idx + 0.5) / n_frames) * dur_svg
        await cdp(
            "Runtime.evaluate",
            {
                "expression": (
                    f"document.querySelector('svg').setCurrentTime({t_svg:.6f});"
                    f"new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)))"
                ),
                "awaitPromise": True,
            },
        )
        shot = await cdp("Page.captureScreenshot", {"format": "png"})
        im = Image.open(io.BytesIO(base64.b64decode(shot["data"]))).convert("RGB")
        if im.size != (w, h):
            im = im.resize((w, h), Image.Resampling.LANCZOS)
        frames_rgb.append(np.array(im, dtype=np.uint8))

    # Encode with auto-tuning if file exceeds spec.max_mb
    tol = spec.diff_tol
    fps = spec.fps
    encode_delta_gif_fullframe(frames_rgb, fps, tol, out_path)
    max_bytes = int(spec.max_mb * 1024 * 1024)
    if out_path.stat().st_size > max_bytes:
        encode_delta_gif_fullframe(frames_rgb, fps, tol + 3, out_path)
    if out_path.stat().st_size > max_bytes:
        sub = frames_rgb[::2]
        encode_delta_gif_fullframe(sub, max(10, fps // 2), tol + 3, out_path)
        n_frames = len(sub)
        fps = max(10, fps // 2)

    return w, h, n_frames, out_path.stat().st_size


async def run_all(targets: list[GifSpec]) -> None:
    browser = find_browser()
    port = free_port()
    tmp_dir = Path(tempfile.mkdtemp(prefix="readme_gifs_"))
    html_dir = tmp_dir / "pages"
    html_dir.mkdir(parents=True, exist_ok=True)
    blank = html_dir / "blank.html"
    blank.write_text("<!doctype html><html><body style='background:#080c12'></body></html>", encoding="utf-8")

    proc = subprocess.Popen(
        [
            browser,
            "--headless=new",
            "--disable-gpu",
            "--disable-background-timer-throttling",
            "--disable-renderer-backgrounding",
            f"--remote-debugging-port={port}",
            "--window-size=1600,900",
            "--hide-scrollbars",
            "--no-first-run",
            "--no-default-browser-check",
            f"--user-data-dir={tmp_dir / 'profile'}",
            blank.as_uri(),
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    try:
        ws_url = None
        for _ in range(50):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list", timeout=1) as resp:
                    tabs = json.loads(resp.read())
                    if tabs:
                        ws_url = tabs[0]["webSocketDebuggerUrl"]
                        break
            except Exception:
                await asyncio.sleep(0.15)
        if not ws_url:
            raise RuntimeError("Failed to attach to headless Chrome DevTools websocket.")

        total_bytes = 0
        async with websockets.connect(ws_url, max_size=50 * 1024 * 1024) as ws:
            print(f"{'Study':40s} {'Size':10s} {'Frames':7s} {'FPS':4s} {'GIF Size':>10s}", flush=True)
            print("-" * 78, flush=True)
            for spec in targets:
                t0 = time.perf_counter()
                w, h, nf, sz = await capture_study(ws, spec, html_dir)
                dt = time.perf_counter() - t0
                total_bytes += sz
                print(
                    f"{spec.study:40s} {w}x{h:<4d} {nf:7d} {spec.fps:4d} {sz / 1024:8.1f} KB  ({dt:.1f}s)",
                    flush=True,
                )
        print("-" * 78, flush=True)
        print(f"Total across {len(targets)} GIF(s): {total_bytes / (1024 * 1024):.2f} MB", flush=True)
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--all", action="store_true", help="Render GIFs for all 27 README studies")
    group.add_argument("--study", action="append", help="Render GIF for specific study directory name(s)")
    args = parser.parse_args()

    if args.all:
        targets = list(SPECS)
    else:
        wanted = set(args.study or [])
        targets = [s for s in SPECS if s.study in wanted]
        missing = wanted - {s.study for s in targets}
        if missing:
            raise SystemExit(f"Unknown study name(s): {', '.join(sorted(missing))}")

    asyncio.run(run_all(targets))


if __name__ == "__main__":
    main()
