"""Serve the local lab and solve changed scenarios on demand."""

import json
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from control import Scenario, simulate
from experiment import ROOT, display_run, read_waveforms
from model import Chain, Wave


class Lab(SimpleHTTPRequestHandler):
    def do_POST(self):
        if self.path != "/simulate":
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 4000:
                raise ValueError("Invalid request length")
            body = json.loads(self.rfile.read(size))
            links = int(body["links"])
            kick = float(body["kick"])
            angle = float(body["angle"])
            frequency = float(body["frequency"])
            amplitude = float(body["amplitude"])
            harmonic = float(body["harmonic"])
            if not (links in (1, 2, 3) and 4 <= frequency <= 25 and 0 <= amplitude <= .12
                    and abs(harmonic) <= .012 and abs(kick) <= 2 and abs(angle) <= .5):
                raise ValueError("Parameter outside lab range")
            scenario = Scenario(angle=angle, kick=kick, launch=body["scenario"] == "launch",
                                assist=body["scenario"] == "assisted")
            result = simulate(Chain(links), Wave(frequency, amplitude, harmonic), scenario, sample_step=.005)
        except (ValueError, KeyError, TypeError, RuntimeError) as error:
            self.send_error(400, str(error))
            return
        content = json.dumps(display_run(result)).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)


if __name__ == "__main__":
    print("Kapitza lab · http://127.0.0.1:8763/web/", flush=True)
    with ThreadingHTTPServer(("127.0.0.1", 8763), partial(Lab, directory=ROOT)) as server:
        server.serve_forever()
