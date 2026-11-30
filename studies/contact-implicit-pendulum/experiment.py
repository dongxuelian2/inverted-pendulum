"""Independent verification and contact-mode selection."""

import json
from pathlib import Path

import numpy as np

from control import simulate
from event_optimize import polish
from model import Plant
from optimize import FORCE, IMPULSE, POWER, REACTION, SPEED, TRAVEL, plan, refine

ROOT = Path(__file__).resolve().parent


def load_references():
    return json.loads((ROOT/"references.json").read_text())


def summarize(plant, reference, run):
    z=run["z"]
    tip=np.array([plant.tip(row[:2]) for row in z])
    gaps=np.array([tip@face.inward-face.offset for face in plant.surfaces])
    aperture=sum(max(0.,float(b[0]-a[0])) for a,b in zip(run["stages"],run["stages"][1:])
                 if a[1]=="attach" and b[1]=="detach" and a[2]==b[2])
    idx=np.searchsorted(run["t"],reference["duration"])
    expected=np.array([0.,reference["end_angle"],0.,0.])
    normal=np.array(run["reaction"])[:,0]
    error=z[-1]-expected
    return {
        "duration_s":reference["duration"],"swing_work_j":float(run["work"][idx]),
        "absolute_work_j":float(run["work"][-1]),
        "end_angle_deg":float(abs(np.rad2deg(np.arctan2(np.sin(error[1]),np.cos(error[1]))))),
        "end_state_error":float(np.max(abs(error))),
        "cart_left_m":float(z[:,0].min()),"cart_right_m":float(z[:,0].max()),
        "peak_cart_speed_m_s":float(np.max(abs(z[:,2]))),
        "peak_cart_force_n":float(np.max(abs(run["force"]))),
        "peak_cart_power_w":float(np.max(abs(run["force"]*z[:,2]))),
        "minimum_tip_gap_m":float(gaps.min()),
        "min_normal_force_n":float(normal.min()),"peak_reaction_n":float(normal.max()),
        "impact_count":len(run["impacts"]),
        "peak_impulse_ns":float(max((i["normal_impulse"] for i in run["impacts"]),default=0.)),
        "supported_s":aperture,"impact_loss_j":float(run["impact_loss"][-1]),
        "max_energy_balance_error_j":float(max(abs(run["balance"]))),
    }


def acceptable(plant, record):
    return (record["end_state_error"]<.07 and record["cart_left_m"]>=max(-TRAVEL,plant.left)
            and record["cart_right_m"]<=min(TRAVEL,plant.right)
            and record["peak_cart_speed_m_s"]<=SPEED and record["peak_cart_force_n"]<=FORCE+1e-8
            and record["peak_cart_power_w"]<=POWER+1e-8 and record["minimum_tip_gap_m"]>=-2e-6
            and record["min_normal_force_n"]>=-1e-5 and record["peak_reaction_n"]<=REACTION
            and record["peak_impulse_ns"]<=IMPULSE)


def solve(plant, seed, policy, intervals=68):
    """Select the lowest-work physically verified candidate in the searched union."""
    pool=[]
    failures=[]

    def consider(candidate):
        try:
            actual=simulate(plant,candidate)
            record=summarize(plant,candidate,actual)
        except RuntimeError as error:
            failures.append(str(error))
            return
        if (acceptable(plant,record)
                and (policy!="avoid" or record["impact_count"]==0)
                and (policy!="exploit" or record["supported_s"]>=.012)):
            pool.append((record["absolute_work_j"],candidate))

    try:
        baseline=plan(plant,seed,"avoid",seed["duration"],intervals=intervals)
        consider(baseline)
    except RuntimeError as error:
        failures.append(str(error).splitlines()[-1])
    if policy=="avoid":
        if pool:
            return min(pool,key=lambda pair:pair[0])[1]
        raise RuntimeError("No physically verified clearance candidate")
    # Preserve a verified incumbent while solving the updated mode union.
    # Using its matching event grid also helps when the coarse relaxation
    # converges to a different corridor branch.
    consider(seed)
    warm=seed
    try:
        warm=plan(plant,seed,"exploit" if policy=="exploit" else "allow",
                  seed["duration"],intervals=intervals)
        consider(warm)
        consider(refine(plant,warm,policy,intervals=56))
    except RuntimeError as error:
        failures.append(str(error).splitlines()[-1])
    supports=(True,) if policy=="exploit" else (False,True)
    if plant.restitution>0:
        supports=tuple(flag for flag in supports if not flag)
    for face in range(len(plant.surfaces)):
        for support in supports:
            for slip in (-1,1):
                try:
                    basis=seed if seed.get("face")==face else warm
                    candidate=polish(plant,basis,face,support,slip,intervals=(44,12,52))
                    consider(candidate)
                except RuntimeError as error:
                    failures.append(str(error).splitlines()[-1])
    if not pool:
        detail = f". Last solver result: {failures[-1]}" if failures else ""
        raise RuntimeError(f"No physically verified {policy} candidate among the tested modes{detail}")
    return min(pool,key=lambda pair:pair[0])[1]


def display(plant, reference, run):
    points=np.array([plant.tip(s[:2]) for s in run["z"]])
    data={key:np.asarray(value).round(7).tolist() for key,value in {
        "t":run["t"],"x":run["z"][:,0],"p":points,"q":run["z"][:,1],"f":run["force"],
        "r":run["reaction"],"mode":run["mode"],"e":run["energy"],"loss":run["impact_loss"],
    }.items()}
    return {**data,"events":run["impacts"],"walls":[[list(s.normal),s.offset,s.name] for s in plant.surfaces],
            "metrics":summarize(plant,reference,run)}
