#!/usr/bin/env python3
"""
server.py - Serves the simulator page and the simulation API (stdlib only, no installs).

Usage:
  python server.py                  # http://127.0.0.1:8000, opens a browser tab
  python server.py --port 8080 --no-browser

API
  POST /api/frame   JSON body {dt, input, cmds, epoch, log_seq, trail_seq}
                    Applies queued commands, advances the sim by dt seconds, and
                    returns the state plus only the log/trail rows the client has
                    not seen yet.
  GET  /api/csv     Last N seconds of the 100 Hz log as text/csv (?seconds=10).
"""
import argparse
import json
import os
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from sim import PRESETS, ROUTES, Sim

ROOT = os.path.dirname(os.path.abspath(__file__))
STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/styles.css": ("styles.css", "text/css; charset=utf-8"),
    "/ui.js": ("ui.js", "application/javascript; charset=utf-8"),
}
MAX_FRAME_DT = 0.5  # seconds; guards against a stalled tab asking for a huge step


class SimService:
    """Owns the single Sim instance. All access goes through the lock."""

    def __init__(self):
        self.sim = Sim()
        self.lock = threading.Lock()

    # ------------------------------------------------------------ commands

    def _apply(self, cmd):
        sim = self.sim
        op = cmd.get("op")
        if op == "params":
            p = {k: float(v) for k, v in cmd.get("p", {}).items() if k in sim.P}
            sim.set_params(p)
        elif op == "preset":
            if cmd["name"] not in PRESETS:
                raise ValueError(f"unknown preset {cmd['name']!r}")
            sim.apply_preset(cmd["name"])
        elif op == "mode":
            if cmd["mode"] not in ("route", "click", "manual"):
                raise ValueError(f"unknown mode {cmd['mode']!r}")
            sim.set_mode(cmd["mode"])
        elif op == "route":
            if cmd["route"] not in ROUTES:
                raise ValueError(f"unknown route {cmd['route']!r}")
            sim.set_route(cmd["route"])
        elif op == "nav":
            if cmd["nav"] not in ("odom", "truth"):
                raise ValueError(f"unknown nav {cmd['nav']!r}")
            sim.set_nav(cmd["nav"])
        elif op == "loop":
            if cmd["loop"] not in ("pi", "open"):
                raise ValueError(f"unknown loop {cmd['loop']!r}")
            sim.set_loop(cmd["loop"])
        elif op == "odom_source":
            if cmd["source"] not in ("encoder", "deadwheel"):
                raise ValueError(f"unknown odometry source {cmd['source']!r}")
            sim.set_odom_source(cmd["source"])
        elif op == "reset_odom":
            sim.reset_odometry()
        elif op == "field":
            sim.field_centric = bool(cmd["on"])
        elif op == "goto":
            sim.go_to(float(cmd["x"]), float(cmd["y"]))
        elif op == "reset":
            sim.reset()
            sim.target = None
            if sim.mode == "click":
                sim.target = {"x": sim.S.x, "y": sim.S.y, "th": 0.0}
        else:
            raise ValueError(f"unknown command {op!r}")

    # ---------------------------------------------------------------- API

    def frame(self, body):
        with self.lock:
            sim = self.sim
            for cmd in body.get("cmds", []):
                self._apply(cmd)
            inp = body.get("input") or {}
            for k in ("forward", "left", "rotate"):
                if k in inp:
                    sim.input[k] = max(-1.0, min(1.0, float(inp[k])))
            dt = max(0.0, min(MAX_FRAME_DT, float(body.get("dt") or 0.0)))
            if dt > 0:
                sim.advance(dt)

            # If the client is on an older epoch the trail/log was cleared since,
            # so it needs everything currently held.
            same_epoch = body.get("epoch") == sim.epoch
            log_since = int(body.get("log_seq", -1)) if same_epoch else -1
            trail_since = int(body.get("trail_seq", -1)) if same_epoch else -1

            return {
                "epoch": sim.epoch,
                "log_seq": sim.log_seq,
                "trail_seq": sim.trail_seq,
                "params": sim.P,
                "slip_threshold": sim.SLIP,
                "mode": sim.mode,
                "route": sim.route,
                "nav": sim.nav,
                "odom_source": sim.odom_source,
                "loop": sim.loop,
                "field_centric": sim.field_centric,
                "target": sim.target,
                "routes": {k: r["name"] for k, r in ROUTES.items()},
                "waypoints": sim.route_waypoints(),
                "active_waypoint": sim.active_waypoint_index(),
                "telemetry": sim.telemetry(),
                "traction": sim.traction_summary(),
                "log": sim.log_since(log_since),
                "trail": sim.trail_since(trail_since),
            }

    def csv(self, seconds):
        with self.lock:
            return self.sim.to_csv(seconds)


def make_handler(service):
    class Handler(BaseHTTPRequestHandler):
        server_version = "MecanumSim/1.0"

        def log_message(self, fmt, *args):  # keep the console quiet
            pass

        def _send(self, code, body, ctype):
            data = body.encode("utf-8") if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, code, obj):
            self._send(code, json.dumps(obj), "application/json; charset=utf-8")

        def do_GET(self):
            url = urlparse(self.path)
            if url.path in STATIC:
                name, ctype = STATIC[url.path]
                with open(os.path.join(ROOT, name), "rb") as f:
                    self._send(200, f.read(), ctype)
            elif url.path == "/api/csv":
                q = parse_qs(url.query)
                seconds = float(q["seconds"][0]) if "seconds" in q else None
                self._send(200, service.csv(seconds), "text/csv; charset=utf-8")
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            if urlparse(self.path).path != "/api/frame":
                return self._json(404, {"error": "not found"})
            try:
                length = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(length) or b"{}")
                result = service.frame(body)
            except (ValueError, KeyError, TypeError) as e:
                return self._json(400, {"error": str(e)})
            self._json(200, result)

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Mecanum simulator server")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--no-browser", action="store_true", help="do not open a browser tab")
    args = ap.parse_args()

    service = SimService()
    httpd = ThreadingHTTPServer((args.host, args.port), make_handler(service))
    url = f"http://{args.host}:{args.port}/"
    print(f"Mecanum simulator running at {url}  (Ctrl+C to stop)")
    if not args.no_browser:
        threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
