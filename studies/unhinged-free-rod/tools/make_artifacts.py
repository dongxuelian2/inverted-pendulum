import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent/"shared"/"trajectory_lab"))

from experiment import benchmark
from support import save_web, svg
from visuals import EDGES, MARKERS, geometry, interactive


def main():
    runs, report = benchmark()
    (HERE/"results.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    config = {"title": "Unhinged rod manipulation",
              "scenes": [{"id": key, "label": label} for key, label in [
                  ("deployment", "Flat-to-upright deployment"), ("toss", "End-over-end toss"),
                  ("disturbance", "Catch and disturbed sliding"),
                  ("low-friction", "Toss with lower friction")]],
              "fields": [{"id": "friction", "label": "Coulomb coefficient", "value": .78,
                          "min": .34, "max": .95, "step": .01},
                         {"id": "kick", "label": "Lateral impulse (N·s)", "value": .007,
                          "min": -.016, "max": .016, "step": .001}],
              "camera": {"yaw": -np.pi/2, "pitch": .05}}
    save_web(HERE, config, {key: interactive(run) for key, run in runs.items()})
    times = np.linspace(0., 2.45, 261)
    panels, edges, markers = [], [], []
    for shift, key in [(-.6,"deployment"), (.6,"disturbance")]:
        t, points, _, _ = geometry(runs[key])
        pose = np.array([np.interp(times, t, j) for j in points.reshape(len(t),-1).T]).T
        pose = pose.reshape(len(times),-1,3)
        pose[:, :, 0] += shift
        offset = len(panels)*pose.shape[1]
        panels.append(pose)
        edges.extend([[a+offset, b+offset, color, width]
                      for a,b,color,width,*_ in EDGES])
        markers.extend([[i+offset,color,radius] for i,color,radius in MARKERS])
    svg(HERE/"animation.svg", times, np.concatenate(panels, axis=1), edges, markers,
        "Unhinged contact, flight and capture",
        "The view follows each platform. Mint arrows measure actual contact force.",
        [0., 0., .20], .52, azimuth=-np.pi/2, elevation=.04,
        label="Flat-to-upright deployment     /     End-over-end toss and capture")


if __name__ == "__main__":
    main()
