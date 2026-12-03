"""Matched fill, rigid-payload, controller and mesh comparisons."""

from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.optimize import brentq

from model import G, Hardware, ModalTank
from control import Reference, simulate

HERE=Path(__file__).resolve().parent
BASE=Hardware(width=.13, depth=.074, height=.148, breadth=.033, ballast_inertia=.24)
CASES={
    "assist": ("assisted", "dispersive", 8, 0.),
    "suppression": ("inhibited", "dispersive", 8, 0.),
    "disturbance": ("assisted", "dispersive", 10, .018),
    "low": ("low", "dispersive", 8, 0.),
    "high": ("high", "dispersive", 8, 0.),
    "rigid": ("rigid-matched", "modal", 0, 0.),
    "rigid-controller": ("rigid-matched", "euler", 64, 0.),
}


def configure(name, depth=None):
    with np.load(HERE/"references.npz",allow_pickle=False) as archive:
        x,u,h=(archive[name+"_"+tag] for tag in ("x","u","h"))
    hw=replace(BASE,depth=float(h) if depth is None else depth)
    return ModalTank(hw,len(x)//2-2,True), Reference(x,u,7.5)


def run(key,depth=None,kick=None):
    selected,model,resolution,nominal=CASES[key]
    p,r=configure(selected,depth)
    return simulate(p,r,model,resolution,nominal if kick is None else kick)


def resonance(hw):
    modes=np.arange(1,10,2)
    k=modes*np.pi/hw.width
    b=2/(np.pi*modes)
    mass=.5*(1+(hw.depth*k)**2/3)
    stiffness=.5*G*hw.depth*k*k
    omega=np.sqrt(stiffness/mass)

    def inertia(w):
        return 1.+np.sum(b*b*w*w/(stiffness-mass*w*w))
    zero=brentq(inertia,omega[0]+1e-6,omega[1]-1e-6)
    physical=np.sqrt(G*k*np.tanh(k*hw.depth))
    return {"dispersive_model_resonances_Hz":(omega/(2*np.pi)).tolist(),
            "rectangular_potential_flow_Hz":(physical/(2*np.pi)).tolist(),
            "first_undamped_base_force_antiresonance_Hz":float(zero/(2*np.pi)),
            "fill_fraction":hw.depth/hw.height}


def benchmark():
    runs={key:run(key) for key in CASES}
    p,r=configure("assisted")
    refined=simulate(p,r,"dispersive",12)
    euler={n:simulate(p,r,"euler",n) for n in (48,96)}
    inh_p,inh_r=configure("inhibited")
    independent=simulate(inh_p,inh_r,"euler",96)
    results={
        "cases":{key:r[-1] for key,r in runs.items()},
        "dispersive_12_modes":refined[-1],
        "dispersive_refinement_max_arm_angle_rad":float(
            np.max(abs(refined[1][:,1]-runs["assist"][1][:,1]))),
        "eulerian":{n:r[-1] for n,r in euler.items()},
        "eulerian_inhibited_96_cells":independent[-1],
        "resonances":[resonance(configure(name)[0].hw)
                      for name in ("low","assisted","high")],
    }
    return runs,results
