"""Compact, auditable replay encoding shared by the static bundle and lab server."""

import base64
import gzip
import json

import numpy as np

from control import PHASES, POWER_CAP, finish_radius
from experiment import FIELD, ROOT, summarize
from geometry import CAP, LENGTH, LOWER, MODULES, OFFSETS, PAIRS, RADIUS, UPPER, NQ, WORK, COUNT


FRAME_LAYOUT = [
    (NQ,1e5),(NQ,1e4),(WORK,1e3),(COUNT,1e4),(3*COUNT,1e3),
    (WORK,1e5),(len(PAIRS),1e3),(WORK,1),(2,1),
]


def schema():
    return {"version":1,"fields":list(FIELD),"stages":list(PHASES),"stations":list(MODULES),
            "lower":LOWER,"upper":UPPER,"length":LENGTH,"offsets":OFFSETS.tolist(),
            "pairs":PAIRS.tolist(),"torque":CAP.reshape(-1).tolist(),
            "power":POWER_CAP.reshape(-1).tolist(),"radius_origin_um":round(RADIUS*1e6),
            "layout":FRAME_LAYOUT}


def values(array, digits=5):
    return np.round(array,digits).tolist()


def case(run,label):
    grid=run["grid"]
    geometry=[]
    previous=None
    for i,radii,volume in run["geometry"]:
        quantized=np.round((radii-RADIUS)*1e6).astype("<i2").reshape(-1)
        if previous is None:
            geometry.append([i,base64.b64encode(quantized.tobytes()).decode()])
        else:
            changed=np.flatnonzero(quantized != previous)
            patch=np.column_stack((changed,quantized[changed].astype(np.int32) & 65535)).astype("<u2")
            geometry.append([i,base64.b64encode(patch.tobytes()).decode()])
        previous=quantized
    telemetry=values(run["telemetry"],5)
    frame_matrix = np.array([np.concatenate([np.ravel(x) for x in frame]) for frame in run["frames"]])
    scale = np.repeat([block[1] for block in FRAME_LAYOUT],[block[0] for block in FRAME_LAYOUT])
    integers = np.rint(frame_matrix*scale).astype(np.int32)
    differences = np.diff(integers,axis=0,prepend=np.zeros_like(integers[:1]))
    frames = base64.b64encode(np.ascontiguousarray(differences.T,dtype="<i4").tobytes()).decode()
    return {"label":label,"settings":run["settings"],"summary":summarize(run),"events":run["events"],
            "anchors":values(run["anchors"],7),"telemetry":telemetry,"frames":frames,
            "stock":{"x":values(grid.x,8),"angle":values(grid.angles,8),
                     "target":values(np.array([finish_radius(x) for x in grid.x]),8),"geometry":geometry}}


def json_bytes(body):
    return json.dumps(body,ensure_ascii=True,allow_nan=False,separators=(",",":")).encode()


def write_payload(body,path,target):
    data=base64.b64encode(gzip.compress(json_bytes(body),compresslevel=9,mtime=0)).decode()
    with path.open("w") as file:
        file.write(f'{target} = [\n')
        for i in range(0,len(data),120):
            file.write(f'  "{data[i:i+120]}",\n')
        file.write('].join("");\n')
    return path.stat().st_size


def bundle(replays,results,freq):
    lead = next(iter(replays))
    directory=ROOT/"web"/"replays"
    directory.mkdir(exist_ok=True)
    tracks = {key:value["label"] for key,value in replays.items() if key != lead}
    payload = {"schema":schema(),"replays":{lead:replays[lead]},"tracks":tracks,"results":results,"frequency":freq}
    size = write_payload(payload,ROOT/"web"/"bundle.js","window.LATHE_BUNDLE")
    for key in tracks:
        path=directory/f"{key}.js"
        size += write_payload(replays[key],path,f'window.LATHE_TRACKS["{key}"]')
    return size
