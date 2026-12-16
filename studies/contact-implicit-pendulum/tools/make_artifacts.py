"""Export independently verified contact trajectories and slow-motion SVG."""

import base64
from dataclasses import replace
import gzip
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from control import simulate
from experiment import ROOT, display, load_references, summarize
from model import Plant


def animate(data):
    times=np.asarray(data["t"])
    event=data["events"][0]["time"]
    slow = times+7*np.clip(times-(event-.045),0,.13)
    i=np.unique(np.r_[np.arange(len(times))[::4],
                      np.flatnonzero(abs(times-event)<.125),len(times)-1])
    tip=np.array(data["p"])[i]*[357,-357]+[421,247]
    bases=np.c_[np.array(data["x"])[i]*357+421,np.full(len(i),247)]
    points=";".join(f"{x:.2f},{y:.2f} {a:.2f},{b:.2f}" for (x,y),(a,b) in zip(bases,tip))
    keytimes=";".join(f"{s/slow[-1]:.6f}" for s in slow[i])
    dur=f"{slow[-1]:.4f}s"
    location=np.array(data["events"][0]["point"])*[357,-357]+[421,247]
    visibility=";".join("1" if abs(t-event)<.045 else "0" for t in times[i])
    loads=";".join("1" if data["mode"][j]>=0 else ".25" for j in i)
    force_arrow=";".join(f"{base[0]:.2f} 212 {base[0]+3.2*data['f'][j]:.2f} 212" for base,j in zip(bases,i))
    s=[
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 465" role="img" aria-labelledby="title desc">',
        '<title id="title">Contact-implicit swing-up</title>',
        '<desc id="desc">A cart swings up using a wall impact followed by supported sliding. The impact is slowed for visibility.</desc>',
        '<rect width="900" height="465" rx="18" fill="#101c2b"/><g font-family="system-ui,sans-serif">',
        '<text x="36" y="50" fill="#f2f6fd" font-size="29" font-weight="650">Swing-up with wall contact</text>',
        '<text x="36" y="77" fill="#a9bfd7" font-size="14">Physically integrated motion · slow motion around impact</text>',
        '<rect x="36" y="101" width="828" height="329" rx="12" fill="#17283c"/>',
        '<rect x="36" y="117" width="242.2" height="301" fill="#122031" opacity="0.88"/>',
        '<rect x="517.39" y="117" width="346.61" height="301" fill="#122031" opacity="0.88"/>',
        '<path d="M 278.2 117 V 418 M 517.39 117 V 418" stroke="#687d9d" stroke-width="2"/>',
        '<path d="M 278.2 247 H 517.39" stroke="#526c8b" stroke-dasharray="5 7"/>',
        f'<polyline points="{points.split(";")[0]}" stroke="#83e8e1" stroke-width="6" stroke-linecap="round">'
        f'<animate attributeName="points" values="{points}" keyTimes="{keytimes}" dur="{dur}" repeatCount="indefinite"/></polyline>',
        f'<polyline points="{force_arrow.split(";")[0]}" fill="none" stroke="#cf9cf2" stroke-width="3">'
        f'<animate attributeName="points" values="{force_arrow}" keyTimes="{keytimes}" dur="{dur}" repeatCount="indefinite"/></polyline>',
    ]
    cart_moves = ";".join(f"{x:.2f} {y:.2f}" for x, y in bases)
    s.append('<rect x="-14" y="-6" width="28" height="12" rx="3" fill="#9ab7d4">'
             f'<animateTransform attributeName="transform" type="translate" dur="{dur}" repeatCount="indefinite" '
             f'values="{cart_moves}" keyTimes="{keytimes}"/></rect>')
    tip_moves = ";".join(f"{x:.2f} {y:.2f}" for x, y in tip)
    s.append('<circle r="6" fill="#ffd096"><animateTransform attributeName="transform" type="translate" '
             f'dur="{dur}" repeatCount="indefinite" values="{tip_moves}" keyTimes="{keytimes}"/></circle>')
    x,y=location
    s.append(f'<path d="M {x+9:.2f} {y:.2f} h-53 m 7 -7 l-7 7 l7 7" fill="none" stroke="#ffbd75" '
             f'stroke-width="3"><animate attributeName="opacity" values="{visibility}" keyTimes="{keytimes}" '
             f'dur="{dur}" repeatCount="indefinite" calcMode="discrete"/></path>')
    ev_slow = slow[int(np.argmin(np.abs(times - event)))]
    ev_x = 36 + 828 * (ev_slow / slow[-1])
    bar_vals = ";".join(f"{828.0 * s_val / slow[-1]:.1f}" for s_val in slow[i])
    s.append('<text x="609" y="150" font-size="15" fill="#ffbd75">Impact impulse</text>'
             '<text x="609" y="178" font-size="15" fill="#cf9cf2">Cart drive</text>'
             f'<text x="609" y="206" font-size="15" fill="#a5e6dc">Supported sliding'
             f'<animate attributeName="opacity" values="{loads}" keyTimes="{keytimes}" dur="{dur}" '
             'repeatCount="indefinite" calcMode="discrete"/></text>'
             '<rect x="36" y="441" width="828" height="2.5" rx="1.2" fill="#1d2e44"/>'
             f'<rect x="36" y="441" width="0" height="2.5" rx="1.2" fill="#83e8e1">'
             f'<animate attributeName="width" values="{bar_vals}" keyTimes="{keytimes}" dur="{dur}" repeatCount="indefinite"/></rect>'
             f'<line x1="{ev_x:.1f}" y1="437" x2="{ev_x:.1f}" y2="447" stroke="#ffbd75" stroke-width="1.3"/>'
             f'<text x="{ev_x+6:.1f}" y="458" font-size="11" fill="#a9bfd7">Wall impact</text></g></svg>')
    (ROOT/"animation.svg").write_text("\n".join(s)+"\n")


if __name__=="__main__":
    settings=load_references()
    data,results={},{}
    for name,entry in settings.items():
        plant=Plant(**entry["plant"])
        ref=entry["reference"]
        run=simulate(plant,ref)
        results[name]=summarize(plant,ref,run)
        if name in ("avoid","allow","exploit","wedge"):
            data[name]=display(plant,ref,run)
    entry=settings["exploit"]
    ref=entry["reference"]
    plant=Plant(**entry["plant"])
    for kick in (.15,.30,-.25,.65):
        record=simulate(plant,ref,kick=kick,kick_time=.64 if 0<kick<=.3 else .80)
        results[f"kick-{kick:g}"]=summarize(plant,ref,record)
        if kick==.30:
            data["recover"]=display(plant,ref,record)
    for mu in (.06,.10,.16):
        modified=replace(plant,friction=mu)
        results[f"mu-{mu:g}"]=summarize(modified,ref,simulate(modified,ref))
    (ROOT/"results.json").write_text(json.dumps(results,indent=2)+"\n")
    packed=base64.b64encode(gzip.compress(json.dumps(data,separators=(",",":")).encode(),mtime=0)).decode()
    (ROOT/"web"/"data.js").write_text('window.CONTACT = "'+packed+'";\n')
    animate(data["exploit"])
