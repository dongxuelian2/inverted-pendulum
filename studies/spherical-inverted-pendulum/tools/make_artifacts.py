"""Write spherical benchmark data and a projected view from the 3D trajectory."""

import base64
import gzip
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from experiment import CASES, ROOT, display, experiment, load_references, summarize


def animation(data):
    values=np.array(data["t"])
    frame=np.unique(np.r_[np.arange(len(values))[::2],len(values)-1])
    scale=np.array([[.79,-.61,0],[-.31,-.43,-.85]])*142
    center=np.array([397,238])
    base=np.c_[data["p"],np.zeros(len(values))]
    tips=base+data["length"]*np.array(data["n"])
    p,q=base@scale.T+center,tips@scale.T+center
    content=[
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 460" role="img" aria-labelledby="title desc">',
        '<title id="title">Spherical inverted pendulum</title>',
        '<desc id="desc">A spatial swing-up followed by a two-dimensional cart path. The cart and tip trails are actual simulated motion.</desc>',
        '<rect width="900" height="460" rx="18" fill="#101c2b"/><g font-family="system-ui,sans-serif">',
        '<text x="36" y="51" fill="#f2f6fe" font-size="29" font-weight="650">Spherical inverted pendulum</text>',
        '<text x="36" y="78" fill="#a9bfd7" font-size="14">Spatial swing-up and planar cart tracking with both drives</text>',
        '<rect x="36" y="100" width="828" height="324" rx="12" fill="#17283c"/>',
    ]
    for d in np.linspace(-1.15,1.15,11):
        for points in ([[d,-1.15,0],[d,1.15,0]],[[-1.15,d,0],[1.15,d,0]]):
            (x,y),(u,v)=(np.asarray(points)-[0,0,.51])@scale.T+center
            content.append(f'<path d="M{x:.1f} {y:.1f}L{u:.1f} {v:.1f}" stroke="#324b65"/>')
    for path,color,label in ((p,"#70ddd9","Cart path"),(q,"#f4b98d","Tip path")):
        points=" ".join(f"{x:.1f},{y:.1f}" for x,y in path)
        content.append(f'<polyline points="{points}" stroke="{color}" stroke-opacity=".38" '
                       'stroke-width="1.8" fill="none"/>')
        y=157 if label.startswith("Cart") else 184
        content.append(f'<text x="704" y="{y}" fill="{color}" font-size="15">{label}</text>')
    key=";".join(f"{i/values[-1]:.6f}" for i in values[frame])
    dur=f"{values[-1]:.3f}s"
    pl=";".join(f"{a:.2f},{b:.2f} {c:.2f},{d:.2f}" for (a,b),(c,d) in zip(p[frame],q[frame]))
    tip_floor=np.c_[tips[:,0],tips[:,1],np.full(len(values),-0.51)]@scale.T+center
    pl_drop=";".join(f"{a:.2f},{b:.2f} {c:.2f},{d:.2f}" for (a,b),(c,d) in zip(q[frame],tip_floor[frame]))
    content.append(f'<polyline fill="none" stroke="#64748b" stroke-width="1.3" stroke-dasharray="3 4" opacity=".8" '
                   f'points="{pl_drop.split(";")[0]}"><animate attributeName="points" dur="{dur}" '
                   f'repeatCount="indefinite" values="{pl_drop}" keyTimes="{key}"/></polyline>')
    drop_mv=";".join(f"{x:.2f} {y:.2f}" for x,y in tip_floor[frame])
    content.append('<circle r="2.8" fill="#64748b" opacity=".8"><animateTransform attributeName="transform" '
                   f'type="translate" dur="{dur}" repeatCount="indefinite" values="{drop_mv}" keyTimes="{key}"/></circle>')
    content.append(f'<polyline fill="none" stroke="#eef5fd" stroke-width="4.5" stroke-linecap="round" '
                   f'points="{pl.split(";")[0]}"><animate attributeName="points" dur="{dur}" repeatCount="indefinite" '
                   f'values="{pl}" keyTimes="{key}"/></polyline>')
    for path,color,radius in ((p,"#70ddd9",6),(q,"#f4b98d",5)):
        translation=";".join(f"{x:.2f} {y:.2f}" for x,y in path[frame])
        content.append(f'<circle r="{radius}" fill="{color}"><animateTransform attributeName="transform" '
                       f'type="translate" dur="{dur}" repeatCount="indefinite" '
                       f'values="{translation}" keyTimes="{key}"/></circle>')
    bar_vals=";".join(f"{828.0 * i / values[-1]:.1f}" for i in values[frame])
    content.append('<rect x="36" y="438" width="828" height="2.5" rx="1.2" fill="#1d2e44"/>')
    content.append('<rect x="36" y="438" width="0" height="2.5" rx="1.2" fill="#70ddd9">'
                   f'<animate attributeName="width" dur="{dur}" repeatCount="indefinite" values="{bar_vals}" keyTimes="{key}"/></rect>')
    content.append("</g></svg>")
    (ROOT/"animation.svg").write_text("\n".join(content)+"\n")


if __name__=="__main__":
    refs=load_references()
    results,data={},{}
    for name in CASES:
        plant,ref,run=experiment(name,refs)
        results[name]=summarize(ref,run)
        data[name]=display(plant,ref,run,0.)
    for offset in (-.028,.025,.045):
        _,ref,run=experiment("recover",refs,initial_offset=offset, kick=.2)
        results[f"offset-{offset:g}"]=summarize(ref,run)
    packed=base64.b64encode(gzip.compress(json.dumps(data,separators=(",",":")).encode(),mtime=0)).decode()
    (ROOT/"results.json").write_text(json.dumps(results,indent=2)+"\n")
    (ROOT/"web"/"data.js").write_text('window.SPHERE = "'+packed+'";\n')
    animation(data["track"])
