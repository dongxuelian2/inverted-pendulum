"""Matched transport, actuator checks and repeatable uncertainty trials."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict

import numpy as np

from control import Curve, Hold, integrate, tracking
from experiment import Scenario, simulate
from model import LOADED, MAST, HALF_ROD, UP, datum, matrix, rod_state, state, thrust_power

SCENES={
    "cooperative": Scenario(),
    "disturbed": Scenario(passes=1,wind=.06,latency=.016,estimate_error=.003),
    "single": Scenario(passes=1,use_same_receiver=True),
    "finite-motor": Scenario(passes=1,rotor_time_constant=.006,verifier="dop853"),
}


def direct_transport(destination, nominal_duration, step=.008):
    goal=destination-(MAST+HALF_ROD)*UP
    z=state(np.array([0.,0.,1.4])+LOADED.center)
    p,v,_=datum(z,LOADED)
    if nominal_duration <= .6:
        raise ValueError("The transport deadline must exceed the settling hold.")
    move=nominal_duration-.6
    curve=Curve(move,p,v,goal,np.zeros(3))
    hold=Hold(goal)
    time=np.linspace(0.,nominal_duration,int(np.ceil(nominal_duration/step))+1)
    dt=time[1]
    energy=0.
    tilt=0.
    thrust=0.
    for t in time[:-1]:
        plan=curve if t<move else hold
        signal=tracking(z,LOADED,plan,t,0.)
        z=integrate(z,LOADED,signal,dt)
        energy+=thrust_power(signal)*dt
        tilt=max(tilt,float(np.degrees(np.arccos(np.clip(matrix(z[6:10])[2,2],-1.,1.)))))
        thrust=max(thrust,float(np.max(signal)))
    rod=rod_state(z,LOADED)
    return {"duration_s":nominal_duration,"energy_J":float(energy),"max_tilt_degrees":tilt,
            "peak_rotor_thrust_N":thrust,"position_error_m":float(np.linalg.norm(rod[:3]-destination)),
            "ending_speed_m_s":float(np.linalg.norm(rod[3:6])),
            "ending_rod_tilt_degrees":float(np.degrees(np.arccos(np.clip(
                matrix(rod[6:10])[2,2],-1.,1.))))}


def uncertainty_trial(case):
    return {"parameters":asdict(case),"outcome":simulate(case)[-1]}


def benchmark():
    runs={key:simulate(case) for key,case in SCENES.items()}
    baseline=simulate(Scenario(passes=1))
    result=baseline[-1]
    destination=baseline[1][-1,2:4].mean(axis=0)
    scenarios=[]
    rng=np.random.default_rng(42)
    for i in range(9):
        scenarios.append(Scenario(passes=1,release_offset=float(rng.uniform(-1.30,1.3)),
                                  wind=float(rng.uniform(0.,.075)),
                                  latency=float(rng.uniform(0.,.023)),
                                  estimate_error=float(rng.uniform(-.006,.006))))
    with ProcessPoolExecutor(max_workers=3) as pool:
        robustness=list(pool.map(uncertainty_trial,scenarios))
    refined=simulate(Scenario(passes=1,verifier="dop853"),step=.004)
    no_handoff=runs["single"][-1]
    report={
        "scenarios":{key:run[-1] for key,run in runs.items()},
        "matched_transport":{
            "destination_m":destination.tolist(),"cooperative_one_delivery":result,
            "single_vehicle_toss":{
                "duration_s":no_handoff["duration_s"],"energy_through_missed_catch_J":
                    no_handoff["energy_each_drone_J"][0],"result":no_handoff["passes"][0]},
            "direct_carry_same_deadline":direct_transport(destination,result["duration_s"]),
            "direct_carry_2_6_seconds":direct_transport(destination,2.60),
        },
        "independent_integration":refined[-1],
        "uncertainty_trials":robustness,
        "successful_uncertainty_trials":sum(x["outcome"]["passed"] for x in robustness),
    }
    return runs,report
