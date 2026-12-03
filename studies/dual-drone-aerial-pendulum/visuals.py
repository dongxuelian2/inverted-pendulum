"""Rotor, gripper and airborne-rod geometry reconstructed from full states."""

from dataclasses import replace
import numpy as np

from benchmark import SCENES
from experiment import simulate
from support import PALETTE, indices, payload

AIR_COLORS=[PALETTE[0],PALETTE[2]]

def geometry(run):
    time,p,thrust,modes,traces,forecasts,_=run
    edges=[[2,3,PALETTE[1],6]]
    for i in range(2):
        edges.append([i,i+4,AIR_COLORS[i],3])
        for j in range(4):
            edges.append([i,6+4*i+j,AIR_COLORS[i],4,4*i+j])
    markers=[[2,"#fff2dc",4],[3,"#ff9d65",4],[4,AIR_COLORS[0],3],[5,AIR_COLORS[1],3]]
    graph=[("Rod altitude (m)",traces[:,0],3),("Rod direction (°)",traces[:,1],1),
           ("Total rotor power (W)",traces[:,2],1),("Rotor energy (J)",traces[:,3],1),
           ("Largest rotor thrust (N)",thrust.max(axis=(1,2)),2)]
    return time,p,edges,markers,graph


def interactive(run):
    t,p,e,m,g=geometry(run)
    center=(p[:,:6].min(axis=(0,1))+p[:,:6].max(axis=(0,1)))/2
    data=payload(t,p,g,e,m,center.tolist(),1.50,1.0)
    _,_,u,modes,_,forecasts,_=run
    for frame,i in zip(data["frames"],indices(t)):
        frame["style"]=[[AIR_COLORS[k//4],round(1.5+.65*value,2)]
                        for k,value in enumerate(u[i].ravel())]
    paths=[(segment,"#ba88bb") for segment in forecasts]
    flying=np.asarray(modes)=="flight"
    ends=np.flatnonzero(flying & ~np.r_[flying[1:],False])
    starts=np.flatnonzero(flying & ~np.r_[False,flying[:-1]])
    paths += [(p[lo:hi+1,2:4].mean(axis=1),"#ffbd77") for lo,hi in zip(starts,ends)]
    fixed=[]
    for path,color in paths:
        keep=indices(np.arange(len(path)),32)
        start=len(fixed)+p.shape[1]
        fixed.extend(np.round(path[keep],5).tolist())
        e.extend([[i-1,i,color,1.2] for i in range(start+1,start+len(keep))])
    data["fixed"]=fixed
    return data


def resimulate(params):
    scene=SCENES[params["scene"]]
    wind,delay=float(params["wind"]),float(params["latency"])
    if not (0.<=wind<=.09 and 0.<=delay<=.030):
        raise ValueError("Choose wind in [0, 0.09] N and delay in [0, 0.030] s.")
    return interactive(simulate(replace(scene,wind=wind,latency=delay)))
