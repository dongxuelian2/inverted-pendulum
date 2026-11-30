"""Local HTTP server for the SVG laboratory and its live numerical backend."""

from dataclasses import asdict
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from threading import BoundedSemaphore
from urllib.parse import urlsplit

from .experiment import PRESETS, ROOT, Request, SearchExhausted, payload, solve_experiment
from .geometry import SCENES
from .model import Plant

ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
}
SOLVER = BoundedSemaphore(1)


class Handler(BaseHTTPRequestHandler):
    def send(self, status, content_type, body):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            return

    def send_json(self, status, data):
        self.send(status, "application/json; charset=utf-8",
                  json.dumps(data, allow_nan=False, separators=(",", ":")).encode("utf-8"))

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/api/scenes":
            self.send_json(HTTPStatus.OK, {"plant": asdict(Plant()), "scenes": {
                key: asdict(SCENES[key]) for key in PRESETS
            }})
        elif path in ASSETS:
            filename, content_type = ASSETS[path]
            self.send(HTTPStatus.OK, content_type, (ROOT / "web" / filename).read_bytes())
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        if urlsplit(self.path).path != "/api/solve":
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        if self.headers.get_content_type() != "application/json":
            self.send_error(HTTPStatus.UNSUPPORTED_MEDIA_TYPE)
            return
        origin = self.headers.get("Origin")
        if origin is not None and origin != "http://" + self.headers.get("Host", ""):
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 4096:
                raise ValueError("Invalid request length")
            fields = json.loads(self.rfile.read(size))
            if not isinstance(fields, dict):
                raise ValueError("Expected an object")
            request = Request(**fields)
        except (ValueError, TypeError) as error:
            self.send_json(HTTPStatus.BAD_REQUEST, {"status": "invalid", "message": str(error)})
            return
        if not SOLVER.acquire(blocking=False):
            self.send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"status": "busy", "message": "Solver busy"})
            return
        try:
            answer = payload(request, solve_experiment(request))
        except SearchExhausted as error:
            self.send_json(HTTPStatus.UNPROCESSABLE_ENTITY,
                           {"status": "search_exhausted", "message": str(error)})
        except ValueError as error:
            self.send_json(HTTPStatus.BAD_REQUEST, {"status": "invalid", "message": str(error)})
        except (RuntimeError, ArithmeticError) as error:
            self.send_json(HTTPStatus.INTERNAL_SERVER_ERROR,
                           {"status": "numerical_error", "message": str(error)})
        else:
            self.send_json(HTTPStatus.OK, answer)
        finally:
            SOLVER.release()


def serve(port):
    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        print(f"Triple pendulum laboratory: http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
