"""One continuous plant trajectory, guarded fixture changes, and repeatable trials."""

from dataclasses import asdict
from pathlib import Path
import time

import numpy as np
from numba import njit

from control import (
    APPROACH, BRAKE, CLAMP, CLEAR, CONTROL_PERIOD, DOCK, DURATIONS, ERECT, FINISH,
    FINISH_IN, LOAD, PHASES, PICK, POWER_CAP, READY, ROUGH, SPIN, UNDOCK, UNLOAD, WITHDRAW,
    Settings, blend, control, finish_radius, limit_effort, reference,
)
from geometry import (
    ANCHORS, ARM, CAP, CHANGER, COUNT, DENSITY, FRONT, HEAD, LENGTH, LOADER, MODULES, NQ,
    REAR, REST, RIGID_BASE, TAIL, WORK, arm_pose, stock_point,
)
from machining import Grid, STOCK_MODULUS, swept_edge
from model import CAPTURE_X, acceleration, contact_force, impulse, plant

ROOT = Path(__file__).resolve().parent
SAMPLE_PERIOD = .040
NOMINAL_DT = .0025
FIELD = (
    "time", "stage", "cycle", "rpm", "goal_rpm", "axis_offset_mm", "axis_tilt_mrad",
    "relative_mm", "absolute_mm", "front_n", "rear_n", "bearing_n", "bend_mm", "power_w",
    "energy_j", "removed_cm3", "load_margin", "grip_mm", "collision_mm", "brace_n",
    "latch_work_j", "cut_work_j", "dissipation_j", "chip_energy_j", "balance_j", "pause",
    "radial_residual_n", "kick_j", "governed_contact_mm",
)
SLICE = {key:i for i,key in enumerate(FIELD)}


@njit(cache=True)
def closest_segments(p, q, a, b):
    """Finite segment distance with clamping and parallel-segment treatment."""
    d, e, r = q-p, b-a, p-a
    dd, ee, de = d @ d,e @ e,d @ e
    dr, er = d @ r,e @ r
    denom = dd*ee-de*de
    u = min(1.,max(0.,(de*er-ee*dr)/denom)) if denom > 1e-14 else 0.
    w = (de*u+er)/ee
    if w < 0.:
        w = 0.
        u = min(1.,max(0.,-dr/dd))
    elif w > 1.:
        w = 1.
        u = min(1.,max(0.,(de-dr)/dd))
    return np.linalg.norm(r+u*d-w*e)


@njit(cache=True)
def clearance(anchors, elbows, wrists):
    minimum = 1e3
    for a in range(COUNT):
        for b in range(a+1,COUNT):
            for i in (0,1):
                for j in (0,1):
                    p,q = (anchors[a],elbows[a]) if i == 0 else (elbows[a],wrists[a])
                    x,y = (anchors[b],elbows[b]) if j == 0 else (elbows[b],wrists[b])
                    minimum = min(minimum,closest_segments(p,q,x,y)-.057)
    return minimum


def settings_geometry(settings):
    rng = np.random.default_rng(settings.seed)
    anchors = ANCHORS.copy()
    bias = 0.
    if settings.seed != 314:
        anchors[:, :2] += rng.normal(0.,.0018,(COUNT,2))
        bias = rng.normal(0.,.00038)
    return anchors,bias


def command(settings,anchors,phase,age,duration,cycle,pause):
    args = (duration,settings.twin,settings.rpm,settings.steady,cycle,anchors,settings.split,settings.rigid,pause)
    q,position,spin = reference(phase,age,*args)
    interval = .0025
    left = reference(phase,age-interval,*args)[0]
    right = reference(phase,age+interval,*args)[0]
    return q,(right-left)/(2.*interval),(right+left-2.*q)/interval**2,position,spin


def duration_for(phase,settings):
    duration = DURATIONS[phase]
    if phase in (ROUGH,FINISH):
        duration /= settings.feed
    if phase == ROUGH and not settings.twin:
        duration *= .554/.315
    return duration


def desired_latches(phase,age,duration,settings,data,q,v,latches,wanted):
    targets = wanted.copy()
    arms,w = data[3],data[4]
    transfer = False
    if phase == CLAMP:
        for m,side in ((HEAD,-1),(TAIL,1)):
            center,jac = stock_point(w[0],w[1],side*LENGTH/2)
            speed = jac @ v[WORK:] - arms[5][m] @ v[m*ARM:(m+1)*ARM]
            alignment = w[3][:,0] @ arms[6][m,:,0]
            if np.linalg.norm(center-arms[4][m]) < .023 and np.linalg.norm(speed) < .19 and alignment > .996:
                targets[m] = 1.
        if min(latches[HEAD],latches[TAIL]) > .995:
            targets[LOADER] = 0.
    if SPIN <= phase <= WITHDRAW and settings.steady:
        targets[REST] = 1.
    if phase in (BRAKE,PICK,UNLOAD,READY):
        targets[REST] = 0.
    if phase == DOCK and age/duration >= .51:
        delta = np.linalg.norm(arms[4][REAR]-arms[4][CHANGER])
        va = arms[5][REAR] @ v[REAR*ARM:(REAR+1)*ARM]
        vc = arms[5][CHANGER] @ v[CHANGER*ARM:(CHANGER+1)*ARM]
        if delta < .017 and np.linalg.norm(va-vc) < .14:
            targets[CHANGER] = 1.
            transfer = (latches[CHANGER] > .86 and age/duration > .79
                        and np.linalg.norm(data[6][CHANGER]) < 80.
                        and abs(q[REAR*ARM+5]+.17) < .085)
    if phase == UNDOCK:
        targets[CHANGER] = 0.
    if phase == PICK:
        point = arms[4][LOADER]
        near = np.linalg.norm(point-q[WORK:WORK+3]) < .023
        ends = [np.linalg.norm(stock_point(w[0],w[1],x)[0]-(point+x*arms[6][LOADER,:,0]))
                for x in (-CAPTURE_X,CAPTURE_X)]
        if near and max(ends) < .027 and np.linalg.norm(v[WORK:WORK+3]) < .15:
            targets[LOADER] = 1.
        if latches[LOADER] > .995:
            targets[HEAD] = targets[TAIL] = 0.
    return targets,transfer


def can_advance(phase,q,v,latches,swapped,settings):
    if phase == CLAMP:
        return min(latches[HEAD],latches[TAIL]) > .995 and latches[LOADER] < .005
    if phase == SPIN:
        return abs(v[WORK+5]-settings.rpm*np.pi/30) < settings.rpm*np.pi/30*.04
    if phase == DOCK:
        return swapped
    if phase == BRAKE:
        return abs(v[WORK+5]) < 2.4
    if phase == PICK:
        return latches[LOADER] > .995 and max(latches[HEAD],latches[TAIL]) < .005
    if phase == LOAD:
        return np.linalg.norm(q[WORK:WORK+2]) < .023
    if phase == UNLOAD:
        return q[WORK+1] < -.55 and latches[LOADER] > .995
    if phase == ERECT:
        if settings.rigid:
            return True
        return np.all(np.abs(q[:WORK].reshape(COUNT,ARM)[:,:2]) < .53)
    return True


@njit(cache=True)
def cut_flags(phase,twin,finish_clear,pause):
    front = phase == ROUGH or phase == CLEAR
    rear = (front and twin) or phase == FINISH or phase == WITHDRAW
    if phase == WITHDRAW and finish_clear:
        rear = False
    if pause > .94:
        front,rear = False,False
    return np.array([front,rear])


def apply_world_impulse(v,evaluation,amount,rigid):
    j = np.zeros(NQ)
    j[REAR*ARM:(REAR+1)*ARM] = evaluation[3][5][REAR,1]
    response = acceleration(evaluation[0],j,rigid)
    before = .5*(v @ evaluation[0] @ v)
    updated = v+amount*response
    return updated,.5*(updated @ evaluation[0] @ updated)-before


@njit(cache=True)
def integrate_step(q,v,dt,u,cap,power,base,anchors,gram,bending,brace,latches,cutter,finish,
                   grid,dx,da,gain,rigid,method):
    rhs = base[5]-base[1]
    efforts = limit_effort(u,v,cap,power)
    rhs[:WORK] += efforts
    a = acceleration(base[0],rhs,rigid)
    q2,v2 = q+.5*dt*v,v+.5*dt*a
    mid = plant(q2,v2,anchors,gram,bending,brace,latches,cutter,finish,grid,dx,da,gain)
    effort2 = limit_effort(u,v2,cap,power)
    rhs = mid[5]-mid[1]
    rhs[:WORK] += effort2
    a2 = acceleration(mid[0],rhs,rigid)
    if method == 0:
        return q+dt*v2,v+dt*a2,mid,effort2,v2
    q3,v3 = q+.5*dt*v2,v+.5*dt*a2
    mid3 = plant(q3,v3,anchors,gram,bending,brace,latches,cutter,finish,grid,dx,da,gain)
    effort3 = limit_effort(u,v3,cap,power)
    rhs = mid3[5]-mid3[1]
    rhs[:WORK] += effort3
    a3 = acceleration(mid3[0],rhs,rigid)
    q4,v4 = q+dt*v3,v+dt*a3
    end = plant(q4,v4,anchors,gram,bending,brace,latches,cutter,finish,grid,dx,da,gain)
    effort4 = limit_effort(u,v4,cap,power)
    rhs = end[5]-end[1]
    rhs[:WORK] += effort4
    a4 = acceleration(end[0],rhs,rigid)
    return q+dt*(v+2.*(v2+v3)+v4)/6.,v+dt*(a+2.*(a2+a3)+a4)/6.,mid,effort2,v2


def simulate(settings=Settings(), *, dt=NOMINAL_DT, nx=113, na=40, method="midpoint", record=True,
             max_time=140., chatter_stop=False, trace=None):
    if method not in ("midpoint","rk4"):
        raise ValueError("Choose midpoint or rk4.")
    stride = round(CONTROL_PERIOD/dt)
    if stride < 1 or abs(stride*dt-CONTROL_PERIOD) > 1e-9:
        raise ValueError("Time step must divide the controller clock.")
    sample = max(1,round(SAMPLE_PERIOD/dt))
    grid = Grid(nx,na)
    radii = grid.blank()
    blank = radii.copy()
    modulus,density = STOCK_MODULUS*settings.flex,DENSITY*settings.density
    gram,bending = grid.properties(radii,modulus,density)
    anchors,bias = settings_geometry(settings)
    phase,cycle = ERECT,0
    age,duration = 0.,duration_for(phase,settings)
    q,v = np.zeros(NQ),np.zeros(NQ)
    q[:WORK],_,_,_,_ = command(settings,anchors,phase,0.,duration,cycle,0.)
    loader = arm_pose(q[LOADER*ARM:(LOADER+1)*ARM],LOADER,anchors)
    q[WORK:WORK+3] = loader[2]
    axis = loader[3][:,0]
    q[WORK+3] = np.arctan2(axis[1],axis[0])
    q[WORK+4] = -np.arctan2(axis[2],np.hypot(axis[0],axis[1]))
    latch = np.zeros(COUNT)
    latch[LOADER] = 1.
    wanted = latch.copy()
    cutter = np.zeros(2,dtype=np.bool_)
    finish = cutter.copy()
    noses = np.array([.028,.028])
    cap = CAP.reshape(-1).copy()
    power = POWER_CAP.reshape(-1).copy()
    independent = method == "rk4"
    simulation_start = time.monotonic()

    def evaluate():
        return plant(q,v,anchors,gram,bending,settings.brace,latch,cutter,finish,radii,grid.dx,grid.da,settings.gain)

    def potential_at(current_latch,data):
        arms,w = data[3],data[4]
        return contact_force(q,v,w[0],w[1],w[3],w[4],w[6],(arms[4],arms[5],arms[6],arms[7]),
                             current_latch,cutter,finish,radii,grid.dx,grid.da,settings.gain)[1]

    data = evaluate()
    initial_energy = data[2]
    u,estimate = np.zeros(WORK),np.zeros(NQ)
    pi = 0.
    totals = np.zeros(8)  # signed motor, absolute motor, passive, cut, contact, latch, chips, impulse
    peak = np.zeros((3,WORK))
    posture_peak = np.zeros((COUNT,2))
    posture_sum = np.zeros(COUNT)
    posture_count = 0
    worst = dict(clearance=np.inf, grip=0., unintended=0., stroke=0., bend=0., allocation=0.,
                 )
    removed = 0.
    shots = []
    rows,frames,event = [],[],[{"time":0.,"stage":PHASES[phase],"cycle":0}]
    status = "timeout"
    swapped = False
    struck = False
    fault_time = -1.
    pause = 0.
    overload_started = -1.
    completed = 0
    target_pose = np.zeros((COUNT,3))
    active = np.zeros(WORK)
    last_pose = q[:WORK].copy()
    collision = clearance(anchors,data[3][0],data[3][3])
    for step in range(round(max_time/dt)+1):
        t = step*dt
        if step % stride == 0:
            if age+1e-9 >= duration and pause < 1e-9 and can_advance(phase,q,v,latch,swapped,settings):
                if phase == READY:
                    completed += 1
                    if completed == settings.cycles:
                        status = "complete"
                        break
                    phase = LOAD
                    cycle += 1
                    swapped = False
                else:
                    phase += 1
                age,duration = 0.,duration_for(phase,settings)
                event.append({"time":t,"stage":PHASES[phase],"cycle":cycle})
            elif age > duration+3.25:
                status = "guard timeout at "+PHASES[phase]
                break
            if phase == ROUGH and age > 1.76 and settings.kick > 0. and not struck:
                v,energy = apply_world_impulse(v,data,settings.kick,settings.rigid)
                totals[7] += energy
                struck = True
                event.append({"time":t,"stage":"External impulse","cycle":cycle})
            if phase == ROUGH and age > 2.15 and fault_time < 0. and settings.fault > 0.:
                fault_time = t
                event.append({"time":t,"stage":"Front elbow trip","cycle":cycle})
            failed = fault_time >= 0. and t < fault_time+settings.fault-1e-9
            if fault_time >= 0. and abs(t-fault_time-settings.fault) < CONTROL_PERIOD*.51:
                event.append({"time":t,"stage":"Front elbow restored","cycle":cycle})
            if chatter_stop and phase in (ROUGH,FINISH) and max(np.linalg.norm(data[6][FRONT]),np.linalg.norm(data[6][REAR])) > 135.:
                if overload_started < 0.:
                    overload_started = t
                    event.append({"time":t,"stage":"Overload retract","cycle":cycle})
            overloaded = overload_started >= 0. and t < overload_started+1.1
            pause = min(1.,pause+CONTROL_PERIOD/.38) if failed or overloaded else max(0.,pause-CONTROL_PERIOD/.65)
            cutter = cut_flags(phase,settings.twin,age > .28,pause)
            wanted,transfer = desired_latches(phase,age,duration,settings,data,q,v,latch,wanted)
            if transfer and not swapped:
                finish[1] = not finish[1]
                noses[1] = .022 if finish[1] else .028
                swapped = True
                event.append({"time":t,"stage":"Insert transferred","cycle":cycle})
            curve = command(settings,anchors,phase,age,duration,cycle,pause)
            active[:] = cap
            if failed:
                active[FRONT*ARM+2] = 0.
            if settings.rigid:
                active.reshape(COUNT,ARM)[list(RIGID_BASE),:2] = 0.
            pi = min(3.8,max(-3.8,pi+.98*CONTROL_PERIOD*(curve[4]-v[WORK+5]))) if curve[4] > 1. else 0.
            estimate += (1.-np.exp(-CONTROL_PERIOD/.016))*(data[5]-estimate)
            u,last_pose,_,_ = control(q,v,*curve,data,estimate,phase,settings.control_mode,pi,anchors,
                                      settings.split,settings.rigid,settings.impedance,bias,active,power,latch)
            target_pose = curve[3]
            if pause > 0.:
                # While the part program is held, its nominal velocity and acceleration are zero.
                u,last_pose,_,_ = control(q,v,curve[0],np.zeros(WORK),np.zeros(WORK),curve[3],curve[4],
                                          data,estimate,phase,settings.control_mode,pi,anchors,settings.split,
                                          settings.rigid,settings.impedance,bias,active,power,latch)
            data = evaluate()
        if step % sample == 0:
            arms,w = data[3],data[4]
            r = data[7]
            spin = float((w[6] @ v[WORK:]) @ w[3][:,0])
            bend = 1000.*np.linalg.norm(q[WORK+6:])
            center_offset = 1000.*np.linalg.norm(q[WORK+1:WORK+3]-np.array([0.,1.20]))
            relative,absolute = 0.,0.
            cutters = np.flatnonzero(cutter)
            for i in cutters:
                m = (FRONT,REAR)[i]
                relative += (r[i,2]-abs(target_pose[m,1]))**2
                absolute += np.sum((arms[4][m]-target_pose[m])**2)
            if len(cutters):
                relative,absolute = 1000.*np.sqrt(np.array([relative,absolute])/len(cutters))
            nz = np.abs(u)/np.maximum(cap,1e-9)
            grip = data[11]
            collision = clearance(anchors,arms[0],arms[3])
            change = data[2]-initial_energy
            ledger = totals[0]-sum(totals[2:5])+totals[5]-totals[6]+totals[7]
            rows.append([t,phase,cycle,30.*spin/np.pi,30.*curve[4]/np.pi,
                         center_offset,1000.*np.linalg.norm(w[3][1:,0]),relative,absolute,
                         np.linalg.norm(data[6][FRONT]),np.linalg.norm(data[6][REAR]),
                         np.linalg.norm(data[6][HEAD])+np.linalg.norm(data[6][TAIL]),bend,
                         np.sum(np.abs(u*v[:WORK])),totals[1],removed*1e6,1.-np.max(nz),
                         1000.*grip,1000.*collision,np.max(np.abs(data[13])),totals[5],
                         totals[3],totals[2],totals[6],change-ledger,pause,
                         np.linalg.norm(data[6][FRONT]+data[6][REAR]),totals[7],1000.*data[12]])
            deviation = q[:WORK].reshape(COUNT,ARM)[:,:4]-last_pose.reshape(COUNT,ARM)[:,:4]
            posture_peak[:,0] = np.maximum(posture_peak[:,0],np.max(np.abs(deviation),axis=1))
            posture_peak[:,1] = np.maximum(posture_peak[:,1],np.max(np.abs(q[:WORK].reshape(COUNT,ARM)[:,:4]),axis=1))
            posture_sum += np.sum(deviation**2,axis=1)
            posture_count += 1
            if record:
                frames.append((q.copy(),v.copy(),u.copy(),latch.copy(),data[6].copy(),
                               last_pose.copy(),data[13].copy(),(active.reshape(COUNT,ARM)>0.).copy(),finish.copy()))
                if len(shots) == 0 or (step//sample)%4 == 0 and removed > shots[-1][2]+1e-9:
                    shots.append((len(rows)-1,radii.copy(),removed))
            worst["clearance"] = min(worst["clearance"],collision)
            worst["allocation"] = max(worst["allocation"],float(np.max(nz)))
            if trace is not None:
                trace(rows[-1])
        if not np.all(np.isfinite(q)) or np.max(np.abs(v)) > 2e3 or q[WORK+2] < .18:
            status = "lost workpiece capture"
            break
        worst["grip"] = max(worst["grip"],data[11])
        worst["unintended"] = max(worst["unintended"],data[12])
        worst["stroke"] = max(worst["stroke"],float(np.max(q[:WORK].reshape(COUNT,ARM)[:,4]-.31)),
                               float(np.max(-.42-q[:WORK].reshape(COUNT,ARM)[:,4])))
        worst["bend"] = max(worst["bend"],np.linalg.norm(q[WORK+6:]))
        old_cut = data[7]
        q,v,mid,mid_effort,mid_v = integrate_step(q,v,dt,u,active,power,data,anchors,gram,bending,
                                                   settings.brace,latch,cutter,finish,radii,grid.dx,
                                                   grid.da,settings.gain,settings.rigid,int(independent))
        mechanical = mid_effort*mid_v[:WORK]
        peak[0] = np.maximum(peak[0],np.abs(mid_effort))
        peak[1] = np.maximum(peak[1],np.abs(mechanical))
        peak[2] = np.maximum(peak[2],np.abs(mid_v[:WORK]))
        totals[:5] += dt*np.array([np.sum(mechanical),np.sum(np.abs(mechanical)),mid[8],mid[9],mid[10]])
        data = evaluate()
        change_latch = latch+np.clip(wanted-latch,-dt/.19,dt/.22)
        if np.max(np.abs(change_latch-latch)) > 1e-12:
            totals[5] += potential_at(change_latch,data)-potential_at(latch,data)
            latch = change_latch
            data = evaluate()
        volume = swept_edge(radii,grid.x,grid.dx,grid.da,old_cut,data[7],noses)
        if np.sum(volume) > 0.:
            removed += float(np.sum(volume))
            old_energy = data[2]
            gram,bending = grid.properties(radii,modulus,density)
            data = evaluate()
            totals[6] += old_energy-data[2]
        step_clearance = clearance(anchors,data[3][0],data[3][3])
        worst["clearance"] = min(worst["clearance"],step_clearance)
        if step_clearance < 0.:
            status = "link interference"
            break
        if worst["stroke"] > .018:
            status = "slider stop overtravel"
            break
        if pause < 1e-9 or phase not in (ROUGH,FINISH):
            age += dt
    if record:
        shots.append((max(0,len(rows)-1),radii.copy(),removed))
    return dict(settings=asdict(settings), status=status, time=float(t), cycles=completed, events=event,
                telemetry=np.array(rows).reshape((-1,len(FIELD))), frames=frames, geometry=shots,
                grid=grid, blank=blank, radii=radii, anchors=anchors, removed=removed,
                gram=gram, totals=totals, peak=peak, worst=worst, posture=np.c_[posture_peak,np.sqrt(posture_sum/max(1,4*posture_count))], wall=time.monotonic()-simulation_start)


def summarize(run):
    grid,radii,events = run["grid"],run["radii"],run["events"]
    profile = np.mean(radii,axis=1)
    targets = np.array([finish_radius(x) for x in grid.x])
    mask = np.abs(grid.x) <= .275
    error = np.abs(profile[mask]-targets[mask])*1e3
    round_error = np.ptp(radii[mask,:],axis=1)*1e3
    data = run["telemetry"]
    phase = data[:,SLICE["stage"]]
    machining = np.isin(phase,[ROUGH,FINISH]) & (data[:,SLICE["pause"]] < .01)
    spin = machining & (data[:,SLICE["goal_rpm"]] > 1.)
    measured = data[machining] if np.any(machining) else data
    rms = lambda values: float(np.sqrt(np.mean(values**2))) if len(values) else 0.
    # A least-squares diameter taper on the straight conical segment.
    cone = (grid.x > -.10) & (grid.x < .044)
    taper = np.polyfit(grid.x[cone],2e3*profile[cone],1)[0]
    work = run["totals"][1]
    recovery = None
    interruptions = [entry["time"] for entry in events if entry["stage"]=="Front elbow trip"]
    if interruptions:
        after = data[(data[:,0]>interruptions[0]+.14) & (phase==ROUGH) & (data[:,SLICE["pause"]]<.005)]
        if len(after):
            recovery = float(after[0,0]-interruptions[0])
    return {
        "status":run["status"],"cycles":run["cycles"],"duration_s":run["time"],
        "removed_cm3":1e6*run["removed"],"stock_mass_kg":float(run["gram"][0,0]),
        "polar_inertia_kg_m2":float(run["gram"][4,4]+run["gram"][5,5]),
        "contour_rms_mm":rms(error),"contour_max_mm":float(np.max(error)),
        "roundness_rms_pv_mm":rms(round_error),"roundness_max_pv_mm":float(np.max(round_error)),
        "taper_diameter_slope_mm_m":float(taper),"taper_target_mm_m":-18/.175,
        "relative_rms_mm":rms(measured[:,SLICE["relative_mm"]]),
        "absolute_rms_mm":rms(measured[:,SLICE["absolute_mm"]]),
        "posture_deg":{name:dict(peak_error=float(angles[0]),peak_tilt=float(angles[1]),rms_error=float(angles[2]))
                       for name,angles in zip(MODULES,np.rad2deg(run["posture"]))},
        "recovery_time_s":recovery,
        "rpm_error_rms":rms(data[spin,SLICE["rpm"]]-data[spin,SLICE["goal_rpm"]]),
        "axis_offset_rms_mm":rms(measured[:,SLICE["axis_offset_mm"]]),
        "axis_tilt_peak_mrad":float(np.max(measured[:,SLICE["axis_tilt_mrad"]])),
        "front_peak_n":float(np.max(measured[:,SLICE["front_n"]])),
        "rear_peak_n":float(np.max(measured[:,SLICE["rear_n"]])),
        "rough_spindle_resultant_rms_n":rms(data[phase == ROUGH,SLICE["radial_residual_n"]]),
        "cut_force_fluctuation_n":float(np.std(measured[:,SLICE["front_n"]]+measured[:,SLICE["rear_n"]])),
        "flex_peak_mm":1e3*run["worst"]["bend"],"wrist_pose_peak_deg":float(np.rad2deg(
            max((np.max(np.abs(frame[0][:WORK].reshape(COUNT,ARM)[:,:4])) for frame in run["frames"]),default=0.))),
        "actuator_effort_peak":[float(x) for x in run["peak"][0]],
        "actuator_power_peak_w":[float(x) for x in run["peak"][1]],
        "mechanical_work_j":float(work),"work_j_cm3":float(work/(run["removed"]*1e6)) if run["removed"]>0. else None,
        "energy_balance_peak_j":float(np.max(np.abs(data[:,SLICE["balance_j"]]))),
        "min_link_clearance_mm":1000.*run["worst"]["clearance"],
        "max_grip_deflection_mm":1000.*run["worst"]["grip"],
        "max_unplanned_penetration_mm":1000.*run["worst"]["unintended"],
        "max_stroke_excess_mm":1000.*run["worst"]["stroke"],
        "peak_brace_n":float(np.max(data[:,SLICE["brace_n"]])),
        "events":events,
    }


if __name__ == "__main__":
    import argparse
    import json

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--architecture",choices=("local","distributed","central","hierarchical","rigid"),default="hierarchical")
    parser.add_argument("--rpm",type=float,default=650.)
    parser.add_argument("--feed",type=float,default=1.)
    parser.add_argument("--kick",type=float,default=0.)
    parser.add_argument("--fault",type=float,default=0.)
    parser.add_argument("--cycles",type=int,default=1)
    parser.add_argument("--gain",type=float,default=1.,help="Cutting coefficient multiplier")
    parser.add_argument("--flex",type=float,default=1.,help="Stock bending modulus multiplier")
    parser.add_argument("--brace",type=float,default=1.,help="Elastic brace scale")
    parser.add_argument("--seed",type=int,default=314)
    parser.add_argument("--overload-retract",action="store_true")
    parser.add_argument("--single",action="store_true")
    parser.add_argument("--no-rest",action="store_true")
    parser.add_argument("--rk4",action="store_true")
    args = parser.parse_args()
    settings = Settings(architecture=args.architecture,rpm=args.rpm,feed=args.feed,kick=args.kick,
                        fault=args.fault,cycles=args.cycles,twin=not args.single,steady=not args.no_rest,
                        gain=args.gain,flex=args.flex,brace=args.brace,seed=args.seed)
    run = simulate(settings,method="rk4" if args.rk4 else "midpoint",chatter_stop=args.overload_retract)
    print(json.dumps(summarize(run),indent=2))
