"""Offline replay and new local simulations with the same nonlinear model."""

import argparse
import gzip
import json
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import threading

from analysis import optimize
from control import ARCHITECTURES, Settings
from experiment import ROOT, simulate
from replay import case, json_bytes

worker = threading.Lock()


def parameters(body):
    limits = {"rpm":(320,1050),"feed":(.65,1.35),"kick":(0,8),"fault":(0,4),
              "brace":(.3,1.75),"split":(.38,.64),"impedance":(.58,1.12),
              "gain":(.65,5.),"flex":(.68,1.40)}
    defaults = Settings()
    values = {}
    for name,(low,high) in limits.items():
        value=float(body.get(name,getattr(defaults,name)))
        if not low <= value <= high:
            raise ValueError(f"{name} is outside the laboratory range [{low}, {high}].")
        values[name]=value
    architecture=body.get("architecture","hierarchical")
    if architecture not in ARCHITECTURES:
        raise ValueError("Unknown feedback architecture.")
    for name in ("twin","steady"):
        values[name]=body.get(name,True)
        if not isinstance(values[name],bool):
            raise ValueError(f"{name} must be a boolean.")
    return Settings(architecture=architecture,**values)


class Lab(SimpleHTTPRequestHandler):
    def do_POST(self):
        if self.path not in ("/api/run","/api/optimize"):
            self.send_error(404)
            return
        if not worker.acquire(blocking=False):
            self.send_error(409,"Another calculation is running.")
            return
        try:
            length=int(self.headers.get("Content-Length","0"))
            if not 0 < length <= 4096:
                raise ValueError("Invalid request length.")
            body=json.loads(self.rfile.read(length))
            settings=parameters(body)
            if self.path == "/api/optimize":
                output=optimize()
            else:
                output=case(simulate(settings,chatter_stop=True),"New simulation")
            response=gzip.compress(json_bytes(output),compresslevel=5,mtime=0)
        except (ValueError,TypeError,RuntimeError) as error:
            self.send_error(400,str(error).encode("ascii","replace").decode())
            return
        finally:
            worker.release()
        self.send_response(200)
        self.send_header("Content-Type","application/json")
        self.send_header("Content-Encoding","gzip")
        self.send_header("Content-Length",str(len(response)))
        self.end_headers()
        self.wfile.write(response)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port",type=int,default=8766)
    args=parser.parse_args()
    host="127.0.0.1"
    print(f"Pendulum Lathe · http://{host}:{args.port}/web/",flush=True)
    with ThreadingHTTPServer((host,args.port),partial(Lab,directory=ROOT)) as server:
        server.serve_forever()
