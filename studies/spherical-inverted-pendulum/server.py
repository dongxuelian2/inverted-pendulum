"""Local solver for spherical swing-up, tracking and disturbance experiments."""

from dataclasses import replace
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json

from experiment import CASES, ROOT, display, experiment, load_references
from model import Plant
from optimize import plan, plan_tracking


class Lab(SimpleHTTPRequestHandler):
    def do_POST(self):
        if self.path != "/simulate":
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length",0))
            if not 0 < size <= 3000:
                raise ValueError("Invalid request length")
            body=json.loads(self.rfile.read(size))
            name=str(body["case"])
            kick,heading=float(body["kick"]),float(body["heading"])
            offset,length=float(body["offset"]),float(body["length"])
            if name not in CASES or not (-2<=kick<=2 and -180<=heading<=180
                                         and -.25<=offset<=.25 and .4<=length<=.7):
                raise ValueError("Parameter outside lab range")
            refs=load_references()
            key,_,follow=CASES[name]
            plant=replace(Plant(),length=length)
            if body.get("replan"):
                seed=refs[key]
                refs[key]=plan(plant,seed,planar=seed["planar"],area=seed["area"],duration=seed["duration"])
                if follow:
                    refs[key+"-track"]=plan_tracking(plant,refs[key])
            p,ref,run=experiment(name,refs,plant=plant,kick=kick,initial_offset=offset)
            result=json.dumps(display(p,ref,run,heading),separators=(",",":")).encode()
        except (RuntimeError,ValueError,TypeError,KeyError) as error:
            self.send_error(400,str(error).splitlines()[-1])
            return
        self.send_response(200)
        self.send_header("Content-Type","application/json")
        self.send_header("Content-Length",str(len(result)))
        self.end_headers()
        self.wfile.write(result)


if __name__=="__main__":
    print("Spherical lab · http://127.0.0.1:8766/web/",flush=True)
    with ThreadingHTTPServer(("127.0.0.1",8766),partial(Lab,directory=ROOT)) as server:
        server.serve_forever()
