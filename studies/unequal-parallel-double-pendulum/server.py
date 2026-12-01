"""Serve and solve the one-actuator parallel double-pendulum experiments."""

from dataclasses import replace
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json

import numpy as np

from control import replay
from experiment import ROOT, display, display_resonance, references
from model import Plant
from optimize import optimize


class Lab(SimpleHTTPRequestHandler):
    def do_POST(self):
        if self.path!="/simulate":
            self.send_error(404)
            return
        try:
            size=int(self.headers.get("Content-Length",0))
            if not 0<size<=3500:
                raise ValueError("Invalid request length")
            body=json.loads(self.rfile.read(size))
            scene=str(body["case"])
            length,mass,inertia=(float(body[key]) for key in ("length","mass","inertia"))
            kick=float(body["kick"])
            if not (.8<=length<=2.2 and .4<=mass<=2.3 and .75<=inertia<=1.40 and abs(kick)<=1.2):
                raise ValueError("Parameter outside lab range")
            base=Plant()
            plant=replace(base,lengths=(base.lengths[0],length*base.lengths[0]),
                          masses=(base.masses[0],mass*base.masses[0]),inertia_factors=(1/3,inertia/3))
            if scene in ("resonance-short","resonance-long"):
                out=display_resonance(plant,int(scene.endswith("long")))
            else:
                refs=references()
                key="joint" if scene=="kick" else scene
                if key not in refs:
                    raise ValueError("Unknown scenario")
                seed=refs[key]["reference"]
                if (np.isclose(length*inertia,1.,atol=1e-5) and all(np.cos(seed["goal"])>0)):
                    raise ValueError("The matching effective lengths leave an unstable unactuated mode.")
                if body.get("replan"):
                    seed=optimize(plant,seed,method=seed["method"],duration=seed["duration"],
                                  start=seed["start"],goal=seed["goal"],intervals=84)
                run=replay(plant,seed,kick=kick,closed=bool(body.get("feedback")))
                out=display(plant,seed,run)
            encoded=json.dumps(out,separators=(",",":")).encode()
        except (ValueError,KeyError,TypeError,RuntimeError,np.linalg.LinAlgError) as error:
            self.send_error(400,str(error).splitlines()[-1])
            return
        self.send_response(200)
        self.send_header("Content-Type","application/json")
        self.send_header("Content-Length",str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)


if __name__=="__main__":
    print("Unequal parallel pendulum lab · http://127.0.0.1:8768/web/",flush=True)
    with ThreadingHTTPServer(("127.0.0.1",8768),partial(Lab,directory=ROOT)) as server:
        server.serve_forever()
