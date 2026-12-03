import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent/"shared"/"trajectory_lab"))

from experiment import benchmark
from support import save_web, svg
from visuals import CENTER, EDGES, MARKERS, RADIUS, geometry, interactive


def main():
    runs, results = benchmark()
    (HERE/"results.json").write_text(json.dumps(results, indent=2)+"\n", encoding="utf-8")
    config = {
        "title": "Spatial double spherical pendulum",
        "scenes": [{"id": name, "label": label} for name, label in [
            ("spatial", "Spatial swing and tracking"),
            ("planar", "Planar swing and tracking"),
            ("disturbance", "Oblique tip impulse"),
            ("planar-disturbance", "Planar swing with oblique impulse"),
            ("open-loop", "Open-loop ablation")]],
        "fields": [{"id": "mass", "label": "Second-link mass scale", "value": 1,
                    "min": .90, "max": 1.10, "step": .01},
                   {"id": "kick", "label": "Tip impulse x (N·s)", "value": .017,
                    "min": -.022, "max": .022, "step": .001}],
        "camera": {"yaw": -.90, "pitch": .43},
    }
    save_web(HERE, config, {name: interactive(run) for name, run in runs.items()})
    t, points, _ = geometry(runs["disturbance"])
    svg(HERE/"animation.svg", t, points, EDGES, MARKERS, "Spatial double spherical pendulum",
        "Independent Cartesian replay of a noncoplanar swing, oblique impulse and two-axis tracking.",
        CENTER, RADIUS, azimuth=-.90, elevation=.36,
        label="Mint: proximal link     Amber: distal link     Pink: cart force")


if __name__ == "__main__":
    main()
