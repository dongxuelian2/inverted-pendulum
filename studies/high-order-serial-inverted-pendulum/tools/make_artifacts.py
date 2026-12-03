import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent/"shared"/"trajectory_lab"))

from experiment import benchmark
from model import Chain
from support import save_web, svg
from visuals import geometry, interactive


def main():
    nominal, disturbed, report = benchmark()
    (HERE/"results.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    config = {
        "title": "Single-input serial pendulums",
        "scenes": [{"id": f"{n}-{key}", "label": f"{n} links · {label}"} for n in (4, 5)
                   for key, label in [("nominal", "nominal"), ("positive", "positive impulse"),
                                      ("negative", "negative impulse"), ("open-loop", "open loop")]],
        "fields": [{"id": "kick", "label": "Distal angular impulse (N·m·s)", "value": .00025,
                    "min": -.0008, "max": .0008, "step": .00005}],
        "camera": {"yaw": -np.pi/2, "pitch": .02},
    }
    save_web(HERE, config, {f"{n}-{case}": interactive(n, run)
                          for (n, case), run in (disturbed | {(n, "nominal"): nominal[n]
                                                            for n in (4, 5)}).items()})
    geometries = [geometry(Chain(n), disturbed[n, "positive"]) for n in (4, 5)]
    t = geometries[0][0]
    all_points, edges, markers = [], [], []
    offset = 0
    for shift, (_, points, links, joints, _) in zip([-1.42, 1.42], geometries):
        points = points.copy()
        points[:, :, 0] += shift
        all_points.append(points)
        edges.extend([[a+offset, b+offset, color, width] for a, b, color, width in links])
        markers.extend([[i+offset, color, size] for i, color, size in joints])
        offset += points.shape[1]
    svg(HERE/"animation.svg", t, np.concatenate(all_points, axis=1), edges, markers,
        "One base motor, four and five passive links",
        "Matched four-second transfers with a distal impulse at two seconds.",
        [0., 0., -.05], 1.16, azimuth=-np.pi/2, elevation=.02,
        label="Four links on the left     Five links on the right")


if __name__ == "__main__":
    main()
