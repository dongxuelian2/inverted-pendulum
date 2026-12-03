import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent/"shared"/"trajectory_lab"))

from experiment import benchmark
from model import Tower
from support import save_web, svg
from visuals import geometry, interactive


def main():
    runs, results = benchmark()
    (HERE/"results.json").write_text(json.dumps(results, indent=2)+"\n", encoding="utf-8")
    config = {"title": "Jointless tensegrity tower",
              "scenes": [{"id": key,"label": label} for key,label in [
                  ("deploy","Active deployment"),("passive-deploy","Fixed-rest deployment"),
                  ("active","Active disturbance recovery"),("passive","Passive disturbance"),
                  ("failure","Impulse and failed cable"),("payload","Payload translation")]],
              "fields": [{"id": "kick","label": "Top impulse (N·s)","value": 0,
                          "min": -.18,"max": .18,"step": .005},
                         {"id": "failure","label": "Failed cable index (−1 for none)",
                          "value": -1,"min": -1,"max": 26,"step": 1}],
              "camera": {"yaw": -.86,"pitch": .22}}
    plant = Tower()
    save_web(HERE,config,{name:interactive(plant,run) for name,run in runs.items()})
    run = runs["deploy"]
    time,points,links,markers,_ = geometry(plant,run)
    widths = {k: 2.6+.29*run[3][:,k] for k in range(len(plant.rods))}
    for k in range(len(plant.cables)):
        widths[len(plant.rods)+k] = .6+.58*np.minimum(4.,run[2][:,k])
    svg(HERE/"animation.svg",time,points,[edge[:4] for edge in links],markers,
        "Cable-driven tensegrity deployment",
        "The loaded upper module rises on six isolated compression members.",
        [0.,0.,.47],.51,azimuth=-.86,elevation=.19,
        label="Amber: compression     Mint: tension",strokes=widths)


if __name__ == "__main__":
    main()
