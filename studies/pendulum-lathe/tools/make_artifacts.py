"""Generate research tables, the deterministic WebGL replays, and the featured SVG."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import argparse
from pathlib import Path
import sys
from xml.sax.saxutils import escape

import numpy as np
from scipy.interpolate import interp1d

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from analysis import eigen_report, frequency_study, optimize
from control import PHASES, ROUGH, Settings
from experiment import ROOT, SLICE, simulate, summarize
from geometry import ARM, COUNT, LENGTH, NQ, PAIRS, WORK, arm_pose, stock_point, work_basis
from machining import Grid
from model import assemble
from replay import bundle, case, json_bytes
from verification import closure_audit, dynamic_audit, impulse_audit


def sampled_projection(run, frames):
    angle=.615
    view=np.array([[np.cos(angle),np.sin(angle),0.],[-.31,.44,-.86]])
    anchors=run["anchors"]
    origin=np.array([331.,379.])
    scale=208.
    projected=lambda p: np.asarray(p) @ view.T*scale+origin
    ground=projected(anchors)
    limbs, tips, centers, sections, endmarks=[],[],[],[],[]
    x=np.linspace(-LENGTH/2,LENGTH/2,21)
    shots=run["geometry"]
    geometry=run["grid"]
    for idx in frames:
        q=run["frames"][idx][0]
        ell,wr,tip=zip(*(arm_pose(q[k*ARM:(k+1)*ARM],k,anchors)[:3] for k in range(COUNT)))
        limbs.append(np.stack([ground,projected(ell),projected(wr)],axis=1))
        tips.append(projected(tip))
        wpos,wjac,_,b,_,material,_=work_basis(q[WORK:],np.zeros(10))
        centers.append(projected(q[WORK:WORK+3]))
        shot=min(np.searchsorted([s[0] for s in shots],idx,side="right")-1,len(shots)-1)
        row=np.mean(shots[max(0,shot)][1],axis=1)
        radius=np.interp(x,geometry.x,row)
        center=np.array([stock_point(wpos,wjac,location)[0] for location in x])
        normal=b[:,2]
        if abs(normal @ view[1]) < .15:
            normal=b[:,1]
        upper=projected(center+radius[:,None]*normal)
        lower=projected(center-radius[:,None]*normal)
        sections.append((upper,lower,radius))
        endmarks.append(projected(center[-1]+.068*material[:,1]))
    return ground,np.array(limbs),np.array(tips),np.array(centers),sections,np.array(endmarks),projected


def feature_svg(run):
    telemetry=run["telemetry"]
    n=len(telemetry)
    rough_start=np.flatnonzero(telemetry[:,SLICE["stage"]]==ROUGH)
    first=int(rough_start[min(35,len(rough_start)-1)]) if len(rough_start) else 0
    frames=np.unique(np.rint(np.linspace(0,n-1,95)).astype(int))
    next_frame=np.argmin(np.abs(frames-first))
    frames=np.r_[frames[next_frame:],frames[:next_frame],frames[next_frame]]
    step_times=np.array([telemetry[i,0] for i in frames])
    step_times=np.maximum(0.,(step_times-step_times[0])%(telemetry[-1,0]+.04))
    step_times[-1]=telemetry[-1,0]+.04
    phases=telemetry[frames,SLICE["stage"]].astype(int)
    seconds=f"{step_times[-1]*.78:.3f}s"
    ground,links,tips,center,sections,marks,project=sampled_projection(run,frames)
    xy=lambda p: f"{p[0]:.1f},{p[1]:.1f}"
    point_series=lambda points:";".join(" ".join(xy(q) for q in p) for p in points)

    def animate(attr,values,discrete=False):
        mode=' calcMode="discrete"' if discrete else ""
        return f'<animate attributeName="{attr}" dur="{seconds}" repeatCount="indefinite" values="{values}"{mode}/>'

    def poly(points,color,width,fill="none",opacity=1.):
        series=point_series(points)
        return (f'<polyline points="{series.split(";")[0]}" fill="{fill}" stroke="{color}" opacity="{opacity}" '
                f'stroke-width="{width}" stroke-linejoin="round" stroke-linecap="round">'
                f'{animate("points",series)}</polyline>')

    def bead(points,r,fill,stroke="none"):
        series=";".join(xy(q) for q in points)
        return (f'<circle r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="1.1" transform="translate({xy(points[0])})">'
                f'<animateTransform attributeName="transform" type="translate" dur="{seconds}" repeatCount="indefinite" '
                f'values="{series}"/></circle>')

    svg=[
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1050 466" role="img" aria-labelledby="title desc">',
        '<title id="title">Pendulum Lathe – an actively stabilized machining system</title>',
        '<desc id="desc">A continuous simulation of seven two-stage pendulum towers handling and machining one rotating flexible workpiece. The radius profile and telemetry come from the simulated cut.</desc>',
        '<defs><linearGradient id="bg" x2="1" y2="1"><stop stop-color="#152c30"/><stop offset="1" stop-color="#0b1519"/></linearGradient>',
        '<linearGradient id="steel" x2="0" y2="1"><stop stop-color="#b6c7bf"/><stop offset=".48" stop-color="#e1e7d7"/><stop offset="1" stop-color="#607775"/></linearGradient>',
        '<pattern id="grid" width="24" height="24" patternUnits="userSpaceOnUse"><path d="M24 0H0V24" fill="none" stroke="#2e454a" stroke-width=".65"/></pattern>',
        '<clipPath id="scene"><rect x="22" y="100" width="642" height="342" rx="11"/></clipPath></defs>',
        '<rect width="1050" height="466" rx="17" fill="#0b1519"/>',
        '<g font-family="system-ui,sans-serif"><text x="27" y="41" fill="#77dec9" font-size="12" font-weight="700" letter-spacing="3">ACTIVE MACHINING SYSTEM</text>',
        '<text x="24" y="76" fill="#ecf4ef" font-size="39" font-weight="695" letter-spacing="-1.7">Pendulum Lathe</text>',
        '<text x="1022" y="41" fill="#a1b9b7" font-size="12" text-anchor="end">7 balanced towers · 14 links · 1 continuous cut cycle</text>',
        '<rect x="22" y="100" width="642" height="342" rx="11" fill="url(#bg)" stroke="#355054"/>',
        '<g clip-path="url(#scene)"><rect x="22" y="100" width="642" height="342" fill="url(#grid)" opacity=".31"/>',
    ]
    for xi in np.linspace(-1.35,1.35,14):
        a,b=project([[xi,-1.23,0.],[xi,1.23,0.]])
        svg.append(f'<path d="M{xy(a)}L{xy(b)}" stroke="#314b4e" stroke-width=".75"/>')
    for yi in np.linspace(-1.23,1.23,12):
        a,b=project([[-1.35,yi,0.],[1.35,yi,0.]])
        svg.append(f'<path d="M{xy(a)}L{xy(b)}" stroke="#314b4e" stroke-width=".75"/>')
    for i,a in enumerate(ground):
        svg.append(f'<ellipse cx="{a[0]:.1f}" cy="{a[1]+3:.1f}" rx="25" ry="10" fill="#081418" opacity=".57"/>')
        svg.append(f'<ellipse cx="{a[0]:.1f}" cy="{a[1]:.1f}" rx="18" ry="8" fill="#2e5556" stroke="#71948e"/>')
    for a,b in PAIRS:
        svg.append(poly(links[:,[a,b],1],"#597e7d",2,opacity=.65))
    for k in np.argsort(ground[:,1]):
        accent="#efab6c" if k in (2,3) else "#5cbdaf"
        svg.append(poly(links[:,k],"#09171a",12.0,opacity=.90))
        svg.append(poly(links[:,k,0:2],"#4b7f81",7.7))
        svg.append(poly(links[:,k,1:],accent,5.5))
        svg.append(bead(links[:,k,1],5.0,"#bacdc5","#406368"))
        svg.append(bead(links[:,k,2],8.0,"#2d4549",accent))
        if k in (2,3,5):
            svg.append(poly(np.stack((links[:,k,2],tips[:,k]),axis=1),accent,3.7))
    silhouettes=np.array([np.vstack([u,d[::-1],u[:1]]) for u,d,_ in sections])
    svg.append(poly(silhouettes,"#bacfc5",1.0,"url(#steel)"))
    svg.append(bead(marks,2.6,"#e69254"))
    svg.append(bead(tips[:,2],3.2,"#ffc488"))
    svg.append(bead(tips[:,3],3.2,"#ffc488"))
    svg.append('</g>')
    labels={PHASES[i]:i for i in range(len(PHASES))}
    for label,k in labels.items():
        show=";".join("1" if p==k else "0" for p in phases)
        svg.append(f'<text x="38" y="123" opacity="{show.split(";")[0]}" fill="#8ce4d5" font-size="12" font-weight="650" letter-spacing="1">{escape(label.upper())}{animate("opacity",show,True)}</text>')
    svg.extend([
        '<rect x="679" y="100" width="349" height="342" rx="11" fill="#111e22" stroke="#355054"/>',
        '<text x="698" y="125" fill="#ddece6" font-weight="650" font-size="15">Workpiece radius</text>',
        '<text x="1006" y="125" fill="#92aaa6" font-size="11" text-anchor="end">AXIAL PROFILE · mm</text>',
        '<path d="M701 150H1005M701 168H1005M701 186H1005M701 204H1005" stroke="#334c4e" stroke-width=".7"/>',
        '<path d="M701 151V204H1005" stroke="#597674" stroke-width=".8" fill="none"/>',
        '<text x="701" y="221" fill="#849d99" font-size="10">−360</text><text x="1005" y="221" fill="#849d99" font-size="10" text-anchor="end">+360</text>',
    ])
    grid=run["grid"]
    target=run["radii"].mean(axis=1)
    final=np.column_stack([701+(grid.x/LENGTH+.5)*304,201-1800*(target-.041)])
    svg.append(f'<polyline points="{" ".join(xy(p) for p in final[::3])}" fill="none" stroke="#e5a66b" stroke-dasharray="3 3" stroke-width="1" opacity=".77"/>')
    profile=np.array([np.c_[np.linspace(701,1005,len(a)) ,201-1800*(a-.041)] for _,_,a in sections])
    svg.append(poly(profile,"#7cdeca",2.15))
    svg.extend([
        '<text x="700" y="245" fill="#7cdeca" font-size="10">● Live surface</text><text x="795" y="245" fill="#e5a66b" font-size="10">┄ Finished surface</text>',
        '<path d="M699 260H1008" stroke="#2e4548"/>',
        '<text x="699" y="283" fill="#ddece6" font-weight="650" font-size="14">Cycle telemetry</text>',
    ])
    for j,(label,key,color) in enumerate((("Spindle speed","rpm","#7fe2cf"),("Cutter load","rear_n","#f3b378"),("Mechanical work","energy_j","#aabcef"))):
        value=telemetry[:,SLICE[key]]
        lo,hi=float(np.min(value)),max(float(np.max(value)),float(np.min(value))+.01)
        y=306+42*j
        svg.append(f'<text x="701" y="{y+4}" fill="#a9bfba" font-size="11">{label}</text>')
        trace=np.c_[np.linspace(811,1006,len(value)),y+14-28*(value-lo)/(hi-lo)]
        svg.append(f'<polyline points="{" ".join(xy(p) for p in trace[::max(1,n//145)])}" stroke="{color}" opacity=".76" fill="none" stroke-width="1.2"/>')
        svg.append(bead(trace[frames],2.5,color))
    svg.append('</g></svg>')
    (ROOT/"animation.svg").write_text("\n".join(svg)+"\n")


def evaluate(job):
    name,settings,numerical=job
    run=simulate(settings,**numerical)
    profile=np.mean(run["radii"],axis=1)
    metrics=summarize(run)
    return name,metrics,run["grid"].x,profile,run


def verify():
    grid=Grid(47,32)
    gram,bending=grid.properties(grid.blank())
    from geometry import ANCHORS, HEIGHT
    generator=np.random.default_rng(314)
    audits=[]
    for spin in (0.,58.,-71.):
        q=generator.normal(0.,.20,NQ)
        q[4:WORK:ARM]*=.45
        q[WORK:WORK+3]=[.012,.006,HEIGHT-.004]
        q[WORK+6:]*=.011
        v=generator.normal(0.,.26,NQ); v[WORK+5]=spin
        jac=np.zeros((2,NQ))
        jac[0,3]=1.
        jac[1,WORK+1]=1.
        audits.append({
            "spin_rad_s":spin,"dynamics":dynamic_audit(q,v,ANCHORS,gram,bending,1.),
            "closure":closure_audit(q,v,ANCHORS,gram,bending),
            "impact":impulse_audit(assemble(q,v,ANCHORS,gram,bending,1.)[0],jac,v,.32),
        })
    return audits


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs",type=int,default=5)
    parser.add_argument("--visual-only",action="store_true")
    args=parser.parse_args()
    base=Settings()
    if args.visual_only:
        current=simulate(base)
        feature_svg(current)
        bundle({"hierarchical":case(current,"Hierarchical · twin tools")},{"cycles":{"hierarchical":summarize(current)}},{})
        return
    scenarios={
        "hierarchical":(base,{}),
        "rigid":(replace(base,architecture="rigid"),{}),
        "local":(replace(base,architecture="local"),{}),
        "distributed":(replace(base,architecture="distributed"),{}),
        "central":(replace(base,architecture="central"),{}),
        "unbraced":(replace(base,brace=0.),{}),
        "nosteady":(replace(base,steady=False),{}),
        "single":(replace(base,twin=False),{}),
        "fault":(replace(base,kick=3.4,fault=.92),{"chatter_stop":True}),
        "repeat":(replace(base,cycles=2),{}),
        "fault_central":(replace(base,architecture="central",kick=3.4,fault=.92),{"chatter_stop":True}),
        "seed_113":(replace(base,seed=113,flex=.78,density=1.08),{}),
        "seed_66447":(replace(base,seed=66447,flex=1.27,density=.94),{}),
        "midpoint_half":(base,{"dt":.00125}),
        "midpoint_quarter":(base,{"dt":.000625}),
        "rk4_half":(base,{"dt":.00125,"method":"rk4"}),
        "coarse_stock":(base,{"nx":57,"na":20}),
        "fine_stock":(base,{"nx":225,"na":80}),
        "high_gain":(replace(base,gain=5.,rpm=475.,feed=1.30,steady=False),{"chatter_stop":True}),
    }
    scanning={}
    for rpm in (430.,650.,890.):
        for feed in (.78,1.18):
            for gain in (1.,2.3):
                key=f"cut_{int(rpm)}_{feed:.2f}_{gain:.1f}"
                scanning[key]=(replace(base,rpm=rpm,feed=feed,gain=gain),{})
    fit=optimize()
    scenarios["optimized"]=(replace(base,brace=fit["brace"],split=fit["split"],impedance=fit["impedance"]),{})
    jobs=[(k,*v) for k,v in (scenarios|scanning).items()]
    report,profiles,replays={}, {}, {}
    selected={"hierarchical":"Hierarchical · twin tools","rigid":"Rigid-bed reference",
              "local":"Local feedback","fault":"Impulse and elbow outage","repeat":"Two successive cycles"}
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for name,metrics,x,profile,run in pool.map(evaluate,jobs):
            report[name]=metrics
            profiles[name]=(x,profile)
            print(f"{name:22s} {metrics['status']:30s} {metrics['duration_s']:6.2f} s "
                  f"RMS {metrics['contour_rms_mm']:.3f} mm residual {metrics['energy_balance_peak_j']:.3f} J",flush=True)
            if name in selected and name != "repeat":
                replays[name]=case(run,selected[name])
            if name=="hierarchical":
                feature_svg(run)
    convergence={}
    y=profiles["midpoint_quarter"][1]
    x=profiles["midpoint_quarter"][0]
    active=np.abs(x)<.276
    for label in ("hierarchical","midpoint_half","rk4_half","coarse_stock","fine_stock"):
        sx,sy=profiles[label]
        error=np.interp(x[active],sx,sy)-y[active]
        convergence[label]={"profile_difference_rms_mm":float(1e3*np.sqrt(np.mean(error**2))),
                            "profile_difference_max_mm":float(1e3*np.max(np.abs(error))),
                            "energy_balance_peak_j":report[label]["energy_balance_peak_j"],
                            "volume_cm3":report[label]["removed_cm3"]}
    frequency=frequency_study()
    results={"modes":eigen_report(base),"cycles":{k:report[k] for k in scenarios},
             "scan":[{"settings":dict(rpm=scanning[k][0].rpm,feed=scanning[k][0].feed,
                                      gain=scanning[k][0].gain),"metrics":report[k]} for k in scanning],
             "convergence":convergence,"search":fit,"independent_checks":verify()}
    (ROOT/"results.json").write_bytes(json_bytes(results)+b"\n")
    (ROOT/"frequency.json").write_bytes(json_bytes(frequency)+b"\n")
    sizes=bundle(replays,{"modes":results["modes"],"cycles":{k:report[k] for k in scenarios}},frequency)
    print(f"Web replay bundle {sizes/1024:.0f} KiB")


if __name__=="__main__":
    main()
