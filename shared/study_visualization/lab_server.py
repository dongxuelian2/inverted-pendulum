"""Serve one study's computed replay and on-demand Python integrations."""
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import argparse
import json
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from artifacts import clean


def serve(study, scenarios, simulate):
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    study = Path(study).resolve()
    root = study.parents[1]

    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *pos, **kw):
            super().__init__(*pos, directory=root, **kw)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path != "/api/simulate":
                super().do_GET()
                return
            query = parse_qs(url.query)
            try:
                name = query["scenario"][0]
                disturbance = float(query.get("disturbance", ["0"])[0])
                factor = float(query.get("resolution", ["1"])[0])
                if name not in scenarios or not -.7 <= disturbance <= 1.5 or factor not in (.5, 1.):
                    raise ValueError("Scenario, disturbance or integration resolution is outside the lab range.")
                if factor == 1.:
                    result = simulate(name, disturbance=disturbance)
                else:
                    from inspect import signature
                    standard_step = signature(simulate).parameters["dt"].default
                    result = simulate(name, disturbance=disturbance, dt=standard_step*factor)
                payload = json.dumps(clean(result), separators=(",", ":")).encode()
                status = HTTPStatus.OK
            except (ValueError, KeyError, RuntimeError, ArithmeticError) as error:
                status = HTTPStatus.BAD_REQUEST
                payload = json.dumps({"error": str(error)}).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

    address = ("127.0.0.1", args.port)
    print(f"http://{address[0]}:{address[1]}/studies/{study.name}/web/", flush=True)
    with ThreadingHTTPServer(address, Handler) as server:
        server.serve_forever()
