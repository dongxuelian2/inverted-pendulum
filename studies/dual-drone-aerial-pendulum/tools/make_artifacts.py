import json
from pathlib import Path
import sys

import numpy as np

HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
sys.path.insert(0,str(HERE.parent.parent/"shared"/"trajectory_lab"))

from benchmark import benchmark
from support import save_web,svg
from visuals import geometry,interactive


def main():
    runs,report=benchmark()
    (HERE/"results.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
    config={"title":"Cooperative aerial toss and catch",
            "scenes":[{"id":key,"label":label} for key,label in [
                ("cooperative","Two alternating catches"),("disturbed","Wind and delayed state packet"),
                ("single","Single receiving drone ablation"),("finite-motor","Finite motor response")]],
            "fields":[{"id":"wind","label":"Wind force scale (N)","value":.06,
                        "min":0,"max":.09,"step":.005},
                       {"id":"latency","label":"Release packet delay (s)","value":.016,
                        "min":0,"max":.03,"step":.002}],
            "camera":{"yaw":-1.28,"pitch":.21}}
    save_web(HERE,config,{key:interactive(run) for key,run in runs.items()})
    run=runs["cooperative"]
    time,points,edges,markers,_=geometry(run)
    p=points.copy()
    # Keep both airframes visible as the formation climbs between handoffs.
    p[:,:,2]-=p[:,:,2].mean(axis=1)[:,None]
    u=run[2].reshape(len(time),8)
    strokes={k:1.9+.75*u[:,edge[4]] for k,edge in enumerate(edges) if len(edge)>4}
    svg(HERE/"animation.svg",time,p,[edge[:4] for edge in edges],markers,
        "Two alternating aerial catches",
        "The camera follows altitude. Each colored arm width tracks its rotor's delivered thrust.",
        [.49,0.,0.],.92,azimuth=-1.24,elevation=.19,
        label="Mint and lilac: independent quadrotors     Amber: free rigid rod",
        strokes=strokes)


if __name__=="__main__":
    main()
