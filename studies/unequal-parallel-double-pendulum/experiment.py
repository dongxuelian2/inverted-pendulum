"""Metric and presentation data for the parallel cart–pendulum experiments."""

from pathlib import Path
import json

import numpy as np

from analysis import resonant_run
from control import replay
from optimize import FORCE, POWER, SPEED, TRAVEL

ROOT=Path(__file__).resolve().parent


def references():
    return json.loads((ROOT/"references.json").read_text())


def wrap(angle):
    return np.arctan2(np.sin(angle),np.cos(angle))


def summarize(plant,reference,run):
    states=run["z"]
    deadline=np.searchsorted(run["t"],reference["duration"])
    delta=wrap(states[:deadline,1]-states[:deadline,2])
    error=states[-1]-np.r_[0,reference["goal"],0,0,0]
    error[1:3]=wrap(error[1:3])
    return {"swing_deadline_s":reference["duration"],"swing_work_j":float(run["work"][deadline]),
            "peak_cart_force_n":float(max(abs(run["force"]))),
            "peak_cart_travel_m":float(max(abs(states[:,0]))),
            "peak_cart_speed_m_s":float(max(abs(states[:,3]))),
            "peak_cart_power_w":float(max(abs(states[:,3]*run["force"]))),
            "path_length_m":float(run["path"][deadline]),
            "rms_phase_gap_deg":float(np.rad2deg(np.sqrt(np.mean(delta**2)))),
            "relative_energy_flux_integral_j":np.trapezoid(run["flux"][:deadline],x=run["t"][:deadline],axis=0).tolist(),
            "final_angle_deg":float(max(abs(np.rad2deg(error[1:3])))),
            "final_state_error":float(max(abs(error))),
            "energy_residual_j":float(max(abs(run["residual"]))),
            "minimum_rod_clearance_m":plant.clearance_bound()}


def within_limits(record):
    return (record["peak_cart_force_n"]<=FORCE+1e-8 and record["peak_cart_travel_m"]<=TRAVEL
            and record["peak_cart_speed_m_s"]<=SPEED and record["peak_cart_power_w"]<=POWER+1e-8
            and record["minimum_rod_clearance_m"]>0)


def display(plant,ref,run):
    z=run["z"]
    phase=wrap(z[:,1]-z[:,2])
    states={"t":run["t"],"x":z[:,0],"q":z[:,1:3],
            "f":run["force"],"e":run["relative"],"energy":run["energy"],
            "p":np.rad2deg(phase),"flux":run["flux"]}
    return pack(plant,states,summarize(plant,ref,run),2)


def display_resonance(plant,target):
    output=resonant_run(plant,target)
    states=output["state"]
    phase=wrap(states[:,1]-states[:,2])
    data={"t":output["time"],"x":states[:,0],"q":states[:,1:3],"f":output["force"],
          "e":output["energy"],"energy":np.asarray([plant.energy(z) for z in states]),
          "p":np.rad2deg(phase),"flux":output["flux"]}
    result={k:output[k] for k in ("frequencies_hz","target","final_cycle_mean_excitation_j","peak_force_n")}
    return pack(plant,data,result,4)


def pack(plant,series,record,stride):
    n=len(series["t"])
    mask=np.unique(np.r_[np.arange(0,n,stride),n-1])
    entry={name:np.asarray(values)[mask].round(7).tolist() for name,values in series.items()}
    return {**entry,"lengths":plant.lengths,"metrics":record}
