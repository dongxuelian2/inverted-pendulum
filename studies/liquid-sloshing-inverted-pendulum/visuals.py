"""Open-tank surface, liquid centroid and measured feedback traces."""

import numpy as np

from experiment import BASE, CASES, run
from support import PALETTE, payload

CENTER=[0.,0.,.02]
RADIUS=.87
WATER_COUNT=16


def geometry(record):
    t,x,u,xx,yy,com,load,internal,_=record
    cart=np.c_[x[:,0],np.zeros(len(t)),np.zeros(len(t))]
    bottom=cart+BASE.length*np.c_[np.sin(x[:,1]),np.zeros(len(t)),np.cos(x[:,1])]
    left=bottom+[-BASE.width/2,0.,0.]
    right=bottom+[BASE.width/2,0.,0.]
    top=np.array([0.,0.,BASE.height])
    fraction=np.linspace(-BASE.width/2,BASE.width/2,WATER_COUNT)
    depth=np.array([np.interp(fraction,coord,height) for coord,height in zip(xx,yy)])
    free=np.stack([bottom[:,None,0]+fraction[None,:],
                   np.zeros_like(depth),bottom[:,None,2]+depth],axis=2)
    liquid=bottom+np.c_[com[:,0],np.zeros(len(t)),com[:,1]]
    vector=bottom+.018*np.c_[load,np.zeros(len(t)),np.zeros(len(t))]
    points=np.concatenate([np.stack([cart,bottom,left,right,left+top,right+top,liquid,vector],axis=1),
                           free],axis=1)
    edges=[[0,1,"#e6edf7",5],[4,2,"#8aa5b2",3],[2,3,"#8aa5b2",3],[3,5,"#8aa5b2",3],
           [1,7,PALETTE[3],3]]
    edges += [[j,j+1,PALETTE[0],2.5] for j in range(8,8+WATER_COUNT-1)]
    markers=[[0,"#e2edf4",5],[6,PALETTE[1],4]]
    traces=[("Arm angle (°)",np.degrees(x[:,1]),1),("Cart force (N)",u,2),
            ("Wall reaction (N)",load,3),("Highest water (mm)",1e3*depth.max(axis=1),1),
            ("Fluid COM x (mm)",1e3*com[:,0],1),("Relative fluid energy (mJ)",1e3*internal,1)]
    return t,points,edges,markers,traces,depth


def interactive(record):
    t,p,e,m,traces,_=geometry(record)
    return payload(t,p,traces,e,m,CENTER,RADIUS,-.70)


def resimulate(params):
    scene=params["scene"]
    kick=float(params["kick"])
    scale=float(params["fill"])
    if not (-.04 <= kick <= .04 and .92 <= scale <= 1.06):
        raise ValueError("Choose a fill multiplier in [0.92, 1.06] and impulse in [−0.04, 0.04].")
    from experiment import configure
    p,_=configure(CASES[scene][0])
    return interactive(run(scene,depth=p.hw.depth*scale,kick=kick))
