"""Serve a standalone beam lab with parameterized replay and collocation."""

import json
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from experiment import CASES, DEADLINE, ROOT, display, load_seeds, run_case
from model import Beam
from optimize import plan


class Lab(SimpleHTTPRequestHandler):
    def do_POST(self):
        if self.path != "/simulate":
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 3000:
                raise ValueError("Invalid request length")
            body = json.loads(self.rfile.read(length))
            name, kick = str(body["case"]), float(body["kick"])
            count, rigidity = int(body["modes"]), float(body["stiffness"])
            if name not in CASES or not (abs(kick) <= 2 and 3 <= count <= 6 and .08 <= rigidity <= .5):
                raise ValueError("Parameter outside lab range")
            seeds = load_seeds()
            design_modes, _, objective = CASES[name]
            if body.get("replan") and design_modes:
                seeds[name] = plan(Beam(modes=design_modes, stiffness=rigidity, quadrature=10),
                                   DEADLINE, seed=seeds[name], intervals=64, objective=objective)
            beam, run = run_case(name, seeds=seeds, kick=kick,
                                 feedback=bool(body.get("feedback")),
                                 replay_modes=count if design_modes else 0, stiffness=rigidity)
            content = json.dumps(display(beam,run),separators=(",",":")).encode()
        except (ValueError, KeyError, TypeError, RuntimeError) as error:
            self.send_error(400, str(error).splitlines()[-1])
            return
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)


if __name__ == "__main__":
    print("Flexible beam lab · http://127.0.0.1:8764/web/", flush=True)
    with ThreadingHTTPServer(("127.0.0.1", 8764), partial(Lab, directory=ROOT)) as server:
        server.serve_forever()
