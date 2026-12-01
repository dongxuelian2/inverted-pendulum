"""Local WebGL lab with new physical contact and actuator simulations."""

import json
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from control import Setup
from experiment import ROOT, display, display_impact, falling_cube, transfer
from model import Cube


class Lab(SimpleHTTPRequestHandler):
    def do_POST(self):
        if self.path != "/simulate":
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 3000:
                raise ValueError("Invalid request length")
            body = json.loads(self.rfile.read(size))
            kick, friction = float(body["kick"]), float(body["friction"])
            restitution, inertia = float(body["restitution"]), float(body["inertia"])
            allocation = str(body["allocation"])
            if not (0 <= kick <= 2 and .12 <= friction <= 1.3 and 0 <= restitution <= .5
                    and .0007 <= inertia <= .002 and allocation in ("bounded","component")):
                raise ValueError("Parameter outside lab range")
            model = Cube(tilted=bool(body.get("tilted")),friction=friction,wheel_inertia=(inertia,)*3)
            case = body["case"]
            if case == "impact":
                payload = display_impact(model,falling_cube(model,restitution))
            else:
                setup = Setup(flywheel=case!="direct", unload=case!="no-unload",
                              kick=kick, allocation=allocation)
                trial = transfer(model,setup)
                if trial["normal"].min() < -1e-5 or trial["margin"].min() < -1e-5 or trial["vertices"][:,:,2].min() < -1e-5:
                    raise ValueError("The requested sticking transfer violates a ground constraint.")
                payload = display(model,trial)
            content = json.dumps(payload,separators=(",",":")).encode()
        except (ValueError, TypeError, KeyError, RuntimeError) as error:
            self.send_error(400,str(error))
            return
        self.send_response(200)
        self.send_header("Content-Type","application/json")
        self.send_header("Content-Length",str(len(content)))
        self.end_headers()
        self.wfile.write(content)


if __name__ == "__main__":
    print("Reaction-wheel cube lab · http://127.0.0.1:8765/web/",flush=True)
    with ThreadingHTTPServer(("127.0.0.1",8765),partial(Lab,directory=ROOT)) as server:
        server.serve_forever()
