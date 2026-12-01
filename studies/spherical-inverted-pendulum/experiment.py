"""Replayed spherical benchmarks, metrics and coordinate-exact view transforms."""

import json
from pathlib import Path

import numpy as np

from control import replay
from model import Plant
from optimize import FORCE, POWER, SPEED

ROOT = Path(__file__).resolve().parent
CASES = {
    "spatial": ("spatial",0.,False), "planar":("planar",0.,False),
    "recover":("spatial",.45,False), "planar-kick":("planar",.45,False),
    "tight-planar":("restricted-planar",0.,False), "tight-spatial":("restricted-spatial",0.,False),
    "fast":("restricted-fast",0.,False), "track":("restricted-fast",.45,True),
    "track-wide":("spatial",.45,True),
}


def load_references():
    return json.loads((ROOT/"references.json").read_text())


def summarize(reference, data):
    z,t = data["z"],data["t"]
    final_angle = np.rad2deg(np.arccos(np.clip(z[-1,6],-1,1)))
    velocity = np.linalg.norm(z[:,2:4],axis=1)
    force = np.linalg.norm(data["f"],axis=1)
    power = abs(np.einsum("ij,ij->i",z[:,2:4],data["f"]))
    swing = np.searchsorted(t,reference["duration"])
    tracking = t>=data["tracking_start"] if data["tracking_start"] is not None else np.zeros(len(t),dtype=bool)
    error = np.linalg.norm(z[:,:2]-data["reference_position"],axis=1)
    return {
        "swing_deadline_s":reference["duration"],"swing_work_j":float(data["work"][swing]),
        "swing_cart_distance_m":float(data["length"][swing]),
        "final_angle_deg":float(final_angle),
        "final_cart_error_m":float(np.linalg.norm(z[-1,:2]-data["goal"])),
        "peak_cart_force_n":float(force.max()),"peak_cart_speed_m_s":float(velocity.max()),
        "peak_power_w":float(power.max()),"peak_elliptic_position":float(
            np.linalg.norm(z[:,:2]/reference["area"],axis=1).max()),
        "max_out_of_plane_tilt_deg":float(np.rad2deg(np.max(abs(np.arcsin(z[:,5].clip(-1,1)))))),
        "peak_tracking_error_m":float(error[tracking].max()) if tracking.any() else None,
        "rms_tracking_error_m":float(np.sqrt(np.mean(error[tracking]**2))) if tracking.any() else None,
        "total_work_j":float(data["work"][-1]),
        "energy_residual_j":float(abs(data["residual"]).max()),
        "tangent_residual":float(max(abs(np.einsum("ij,ij->i",z[:,4:7],z[:,7:10])))),
        "unit_sphere_residual":float(max(abs(np.linalg.norm(z[:,4:7],axis=1)-1))),
    }


def passes_limits(record):
    return (record["peak_cart_force_n"] <= FORCE+1e-8 and record["peak_cart_speed_m_s"] <= SPEED
            and record["peak_power_w"] <= POWER+1e-8 and record["peak_elliptic_position"] <= 1.)


def heading_matrix(degrees):
    angle=np.deg2rad(degrees)
    c,s=np.cos(angle),np.sin(angle)
    return np.array([[c,-s],[s,c]])


def display(plant,reference,data,heading):
    rotate=heading_matrix(heading)
    z=data["z"]
    direction=z[:,4:7].copy()
    direction[:,:2]=direction[:,:2]@rotate.T
    target=data["reference_position"]@rotate.T
    position=z[:,:2]@rotate.T
    energy=data["e"]
    angles=np.rad2deg(np.arccos(z[:,6].clip(-1,1)))
    angles=np.c_[angles,np.rad2deg(np.arcsin(z[:,5].clip(-1,1)))]
    samples=np.unique(np.r_[np.arange(0,len(z),2),len(z)-1])
    columns={"t":data["t"],"p":position,"n":direction,
             "f":data["f"]@rotate.T,"d":target,"e":energy,"a":angles}
    result={k:v[samples].round(7).tolist() for k,v in columns.items()}
    result.update(length=plant.length,area=reference["area"],heading=heading,
                  metrics=summarize(reference,data))
    return result


def experiment(name,refs,**kwargs):
    key, kick, follow = CASES[name]
    options = {"kick":kick,"follow":follow,"tracking":refs.get(key+"-track"),**kwargs}
    plant=options.pop("plant",Plant())
    reference=refs[key]
    return plant,reference,replay(plant,reference,**options)
