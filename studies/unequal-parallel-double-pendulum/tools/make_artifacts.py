"""Render actual joint trajectories, frequency runs and controllability map."""

import base64
from dataclasses import replace
import gzip
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from analysis import pole_grid, spectrum
from control import replay
from experiment import ROOT, display, display_resonance, references, summarize
from model import Plant


def animation(data):
    t=np.asarray(data["t"])
    frames=np.unique(np.r_[np.arange(len(t))[::2],len(t)-1])
    duration=f"{t[-1]:.3f}s"
    times=";".join(f"{x/t[-1]:.6f}" for x in t[frames])
    center=435+np.array(data["x"])*236
    q=np.array(data["q"])
    colors=("#80e7db","#ffbc83")
    parts=[
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 535" role="img" aria-labelledby="title desc">',
        '<title id="title">Unequal parallel double inverted pendulum</title>',
        '<desc id="desc">A single cart actuator swings two rods of different lengths from hanging to upright.</desc>',
        '<rect width="900" height="535" rx="18" fill="#101c2b"/><g font-family="system-ui,sans-serif">',
        '<text x="36" y="51" font-size="29" font-weight="650" fill="#f3f7ff">Unequal parallel pendulums</text>',
        '<text x="36" y="77" fill="#a9bfd7" font-size="14">One drive · independent passive axes · optimized phase coordination</text>',
        '<rect x="36" y="100" width="828" height="395" rx="12" fill="#17283c"/>',
        '<path d="M 142 296 H 728" stroke="#526b86" stroke-width="2"/>',
        '<path d="M 435 289 V 303" stroke="#526b86" stroke-width="1.4"/>',
    ]
    moves=";".join(f"{x:.2f} 296" for x in center[frames])
    f_tips=np.clip(np.asarray(data["f"])[frames]*2.2,-42.0,42.0)
    f_x2=";".join(f"{v:.1f}" for v in f_tips)
    f_heads=[]
    for v in f_tips:
        if abs(v)<3.0:
            f_heads.append(f"M{v:.1f} 22h0")
        else:
            s=1 if v>0 else -1
            f_heads.append(f"M{v-5*s:.1f} 18.5L{v:.1f} 22L{v-5*s:.1f} 25.5")
    parts.append('<g>'
                 '<line x1="0" y1="0" x2="0" y2="-195" stroke="#334155" stroke-width="1.2" stroke-dasharray="4 6"/>'
                 '<rect x="-28" y="-9" width="56" height="23" rx="5" fill="#8da7c6"/>'
                 f'<line x1="0" y1="22" x2="{f_tips[0]:.1f}" y2="22" stroke="#80e7db" stroke-width="2.2" stroke-linecap="round">'
                 f'<animate attributeName="x2" dur="{duration}" repeatCount="indefinite" values="{f_x2}" keyTimes="{times}"/></line>'
                 f'<path d="{f_heads[0]}" fill="none" stroke="#80e7db" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">'
                 f'<animate attributeName="d" dur="{duration}" repeatCount="indefinite" values="{";".join(f_heads)}" keyTimes="{times}"/></path>'
                 f'<animateTransform attributeName="transform" type="translate" dur="{duration}" '
                 f'repeatCount="indefinite" values="{moves}" keyTimes="{times}"/></g>')
    for i,(color,length,offset) in enumerate(zip(colors,data["lengths"],(-14,14))):
        x0=center+offset
        z0=np.full(len(center),296.)
        x1=x0+236*length*np.sin(q[:,i])
        z1=z0-236*length*np.cos(q[:,i])
        positions=np.c_[x0,z0,x1,z1][frames]
        path=";".join(f"{u:.2f},{v:.2f} {a:.2f},{b:.2f}" for u,v,a,b in positions)
        moves=";".join(f"{u:.2f} {v:.2f}" for u,v in zip(x1[frames],z1[frames]))
        parts.append(f'<polyline points="{path.split(";")[0]}" fill="none" stroke="{color}" '
                     'stroke-width="5" stroke-linecap="round">'
                     f'<animate attributeName="points" dur="{duration}" repeatCount="indefinite" '
                     f'values="{path}" keyTimes="{times}"/></polyline>')
        parts.append(f'<circle r="5.4" fill="{color}"><animateTransform attributeName="transform" '
                     f'type="translate" dur="{duration}" repeatCount="indefinite" values="{moves}" keyTimes="{times}"/></circle>')
        parts.append(f'<text x="715" y="{150+27*i}" fill="{color}" font-size="14">'
                     f'{"Short" if i==0 else "Long"} · {length:.2f} m</text>')
    bar_vals=";".join(f"{828.0 * x / t[-1]:.1f}" for x in t[frames])
    parts.append('<rect x="36" y="510" width="828" height="2.5" rx="1.2" fill="#1d2e44"/>')
    parts.append('<rect x="36" y="510" width="0" height="2.5" rx="1.2" fill="#80e7db">'
                 f'<animate attributeName="width" dur="{duration}" repeatCount="indefinite" values="{bar_vals}" keyTimes="{times}"/></rect>')
    parts.append("</g></svg>")
    (ROOT/"animation.svg").write_text("\n".join(parts)+"\n")


def condition_map():
    data=pole_grid()
    x,y=np.array(data["length_ratio"]),np.array(data["inertia_ratio"])
    z=np.array(data["log_condition"])
    fig,ax=plt.subplots(figsize=(8.8,4.4),layout="constrained")
    fig.patch.set_facecolor("#101c2b")
    ax.set_facecolor("#101c2b")
    mesh=ax.contourf(x,y,z,levels=[1,1.3,1.6,2,2.5,3,4,5,7],cmap="magma",extend="both")
    xcut=x[(1/x>=y[0])&(1/x<=y[-1])]
    ax.plot(xcut,1/xcut,"--",color="#91e8e6",lw=1.7,label="Equal effective length")
    ax.scatter([.77/.43],[1],marker="*",s=115,color="#83e7df",label="Nominal pair")
    ax.set(xlabel="Rod length ratio",ylabel="Normalized inertia factor ratio",
           title="Double-upright controllability condition number")
    ax.tick_params(colors="#bbcde1")
    ax.legend(loc="upper right",facecolor="#1c2d45",labelcolor="#f0f4fc")
    for lab in (ax.xaxis.label,ax.yaxis.label,ax.title):
        lab.set_color("#edf3fa")
    cb=fig.colorbar(mesh,ax=ax,label="log₁₀ κ")
    cb.ax.tick_params(colors="#c6d7e8")
    cb.ax.yaxis.label.set_color("#edf3fa")
    path=ROOT/"conditioning.svg"
    with matplotlib.rc_context({"svg.fonttype":"none","svg.hashsalt":"unequal-parallel"}):
        fig.savefig(path,metadata={"Date":None})
    path.write_text("\n".join(line.rstrip() for line in path.read_text().splitlines())+"\n")
    plt.close(fig)


def main():
    data,records={},{}
    cases=references()
    for name,entry in cases.items():
        plant=replace(Plant(),lengths=tuple(entry["lengths"]))
        ref=entry["reference"]
        run=replay(plant,ref)
        records[name]=summarize(plant,ref,run)
        if name in ("joint","sync","sequence","mixed","lower","near-1.02"):
            data[name]=display(plant,ref,run)
        if name.startswith("near-"):
            record=replay(plant,ref,kick=.20)
            records[name+"-kick"]=summarize(plant,ref,record)
            records[name]["conditioning_singular_values"]=spectrum(plant).tolist()
    ref=cases["joint"]["reference"]
    p=Plant()
    kick=replay(p,ref,kick=.39)
    records["kick"]=summarize(p,ref,kick)
    data["kick"]=display(p,ref,kick)
    data["resonance-short"]=display_resonance(p,0)
    data["resonance-long"]=display_resonance(p,1)
    for key in ("resonance-short","resonance-long"):
        records[key]=data[key]["metrics"]
    records["mass_ratio_conditioning"]={}
    for ratio in (.45,.75,1.,1.6,2.2):
        altered=replace(p,masses=(p.masses[0],p.masses[0]*ratio))
        singular=spectrum(altered)
        records["mass_ratio_conditioning"][str(ratio)]=float(singular[0]/singular[-1])
    (ROOT/"results.json").write_text(json.dumps(records,indent=2)+"\n")
    packed=base64.b64encode(gzip.compress(json.dumps(data,separators=(",",":")).encode(),mtime=0)).decode()
    (ROOT/"web"/"data.js").write_text('window.PARALLEL = "'+packed+'";\n')
    animation(data["joint"])
    condition_map()


if __name__=="__main__":
    main()
