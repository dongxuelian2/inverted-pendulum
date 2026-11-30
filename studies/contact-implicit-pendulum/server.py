"""Serve the wall-contact laboratory and optimize new admissible trajectories."""

from dataclasses import replace
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json

from control import simulate
from experiment import ROOT, display, load_references, solve
from model import Plant


class Lab(SimpleHTTPRequestHandler):
    def do_POST(self):
        if self.path != "/simulate":
            self.send_error(404)
            return
        try:
            n=int(self.headers.get("Content-Length",0))
            if not 0<n<=3000:
                raise ValueError("Invalid request length")
            body=json.loads(self.rfile.read(n))
            name=str(body["case"])
            friction,restitution=float(body["friction"]),float(body["restitution"])
            kick,time=float(body["kick"]),float(body["kickTime"])
            left,right=float(body["left"]),float(body["right"])
            choices=load_references()
            if name not in choices or not (.02<=friction<=.30 and 0<=restitution<=.4 and
                    -1.5<=kick<=1.5 and 0<time<2.7 and -.72<=left<=-.33 and .20<=right<=.6):
                raise ValueError("Parameter outside lab range")
            entry=choices[name]
            model=replace(Plant(**entry["plant"]),left=left,right=right,
                          friction=friction,restitution=restitution)
            reference=entry["reference"]
            if body.get("replan"):
                reference=solve(model,reference,reference["policy"])
            trajectory=simulate(model,reference,kick=kick,kick_time=time,feedback=bool(body.get("feedback")))
            result=json.dumps(display(model,reference,trajectory),separators=(",",":")).encode()
        except (ValueError,RuntimeError,KeyError,TypeError) as error:
            self.send_error(400,str(error).splitlines()[-1])
            return
        self.send_response(200)
        self.send_header("Content-Type","application/json")
        self.send_header("Content-Length",str(len(result)))
        self.end_headers()
        self.wfile.write(result)


if __name__=="__main__":
    print("Contact lab · http://127.0.0.1:8767/web/",flush=True)
    with ThreadingHTTPServer(("127.0.0.1",8767),partial(Lab,directory=ROOT)) as server:
        server.serve_forever()
