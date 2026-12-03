import json
from pathlib import Path
import sys

import numpy as np

HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
sys.path.insert(0,str(HERE.parent.parent/"shared"/"trajectory_lab"))

from experiment import BASE, benchmark
from support import indices, save_web, svg
from visuals import CENTER, RADIUS, geometry, interactive


def tank_detail(path,time,depth,center):
    keep=indices(time,88)
    scale=680.
    x=540+np.linspace(0,BASE.width*scale,depth.shape[1])
    def water(y):
        free=" L ".join(f"{a:.2f} {207-b*scale:.2f}" for a,b in zip(x,y))
        return f"M {x[0]:.2f} 207 L "+free+f" L {x[-1]:.2f} 207 Z"
    duration=time[-1]+.65
    key_times=";".join(f"{v/duration:.6f}" for v in np.r_[time[keep],duration])
    values=[water(depth[i]) for i in keep]+[water(depth[-1])]
    liquid=";".join(values)
    c=center[keep,0]
    cx=540+BASE.width*scale/2+scale*c
    cx_values=";".join(f"{v:.3f}" for v in np.r_[cx,cx[-1]])
    text=f"""
<rect x="525" y="77" width="170" height="154" rx="9" fill="#132839" opacity=".94"/>
<text x="539" y="96" font-family="system-ui" font-size="12" fill="#d6e5ee">Tank section · 0.68 px/mm</text>
<path d="{values[0]}" fill="#58bfba" fill-opacity=".72" stroke="#a4f4e5" stroke-width="1.5">
 <animate attributeName="d" values="{liquid}" keyTimes="{key_times}" dur="{duration:.5f}s" repeatCount="indefinite"/>
</path>
<circle cx="{cx[0]:.3f}" cy="216" r="4" fill="#ffbd77">
 <animate attributeName="cx" values="{cx_values}" keyTimes="{key_times}" dur="{duration:.5f}s" repeatCount="indefinite"/>
</circle>"""
    source=path.read_text()
    path.write_text(source.replace("</svg>",text+"</svg>"),encoding="utf-8")


def main():
    runs,result=benchmark()
    (HERE/"results.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    config={"title":"Open-tank fluid–structure swing-up",
            "scenes":[{"id":key,"label":label} for key,label in [
                ("assist","Phase-assisted swing"),("suppression","Slosh penalty"),
                ("disturbance","Mid-swing cart impulse"),("low","37.2% fill"),
                ("high","57.4% fill"),("rigid","Equal rigid mass"),
                ("rigid-controller","Rigid controller on liquid")]],
            "fields":[{"id":"kick","label":"Cart impulse (N·s)","value":.018,
                       "min":-.04,"max":.04,"step":.002},
                      {"id":"fill","label":"Fill multiplier","value":1.,
                       "min":.92,"max":1.06,"step":.01}],
            "camera":{"yaw":-np.pi/2,"pitch":.05}}
    save_web(HERE,config,{key:interactive(value) for key,value in runs.items()})
    main_run=runs["disturbance"]
    t,points,edges,markers,_,water=geometry(main_run)
    animation=HERE/"animation.svg"
    svg(animation,t,points,edges,markers,"Fluid–structure swing-up",
        "The surface and orange center-of-mass marker come from the coupled solver.",
        CENTER,RADIUS,azimuth=-np.pi/2,elevation=.06,
        label="Mint: surface     Pink: horizontal fluid load")
    tank_detail(animation,t,water,main_run[5])


if __name__=="__main__":
    main()
