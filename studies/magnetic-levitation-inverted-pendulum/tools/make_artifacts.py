import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent/"shared"/"trajectory_lab"))

from experiment import benchmark
from support import save_web, svg
from visuals import COILS, geometry, interactive


def main():
    runs, report = benchmark()
    (HERE/"results.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    config = {"title": "Six-axis magnetic suspension",
              "scenes": [{"id": "tracking", "label": "Tilt capture and spatial tracking"},
                         {"id": "winding", "label": "Finite winding pack"},
                         {"id": "capture", "label": "37° initial tilt"}],
              "fields": [{"id": "tilt", "label": "Initial tilt (°)", "value": 25, "min": 0,
                          "max": 40, "step": .5},
                         {"id": "kick", "label": "Impulse scale (N·s)", "value": .0011,
                          "min": 0, "max": .002, "step": .0001}],
              "camera": {"yaw": -1.10, "pitch": .24}}
    save_web(HERE, config, {name: interactive(run) for name, run in runs.items()})
    import numpy as np
    t, p, e, m, current, _ = geometry(runs["tracking"])
    # Only two coils lie in front of the projection and carry animated widths.
    original = p.shape[1]
    rings = COILS.path[[9, 15]]
    constant_points = np.broadcast_to(rings.reshape(-1, 3), (len(t), 20, 3))
    p = np.concatenate([p, constant_points], axis=1)
    strokes = {}
    for j, coil in enumerate([9, 15]):
        for k in range(10):
            strokes[len(e)] = .8+.6*abs(current[:, coil])
            e.append([original+10*j+k, original+10*j+(k+1)%10, "#527f9b", 1])
    svg(HERE/"animation.svg", t, p, e, m, "Six-axis magnetic suspension",
        "Filament current controls the force, torque and 3D pose of a free rod.",
        [0., 0., 0.], .065, azimuth=-1.10,
        label="Mint: force     Pink: torque     Lilac: local field", strokes=strokes)


if __name__ == "__main__":
    main()
