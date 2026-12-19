"""Local web server (stdlib only).

Serves the dashboard pages and these endpoints:
  GET /                -> dashboard
  GET /api/state       -> current snapshot (JSON)
  GET /api/history     -> recent motion track + events + occupancy heatmap
  GET /api/lab         -> lab model geometry (404 without --lab)
  GET /map             -> zone map page
  GET /activity        -> activity page (record labelled examples)
  GET /vitals          -> CSI page: breathing, through-wall motion, posture
  POST /api/posture/record|stop|clear   -> label recording for the posture classifier
  POST /api/activity/record|stop|clear  -> label recording for the classifier
  POST /api/recalibrate                 -> relearn the quiet room
  (POSTs must be application/json, so a cross-site form cannot trigger them)
  GET /api/stream      -> Server-Sent Events: live snapshots + discrete events

No framework, no websockets — just http.server + SSE so it runs anywhere Python
runs, on localhost, private to the machine.
"""

from __future__ import annotations

import json
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional

from .engine import SensingEngine
from .store import Store

_WEB_DIR = os.path.join(os.path.dirname(__file__), "web")


class _Handler(BaseHTTPRequestHandler):
    engine: SensingEngine = None       # set on the server class
    store: Optional[Store] = None

    def log_message(self, *args):       # silence default logging
        pass

    def _send(self, code, body: bytes, ctype="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/" or path == "/index.html":
            return self._serve_file("index.html", "text/html; charset=utf-8")
        if path == "/lab":
            return self._serve_file("lab.html", "text/html; charset=utf-8")
        if path == "/activity":
            return self._serve_file("activity.html", "text/html; charset=utf-8")
        if path == "/map":
            return self._serve_file("map.html", "text/html; charset=utf-8")
        if path == "/vitals":
            return self._serve_file("vitals.html", "text/html; charset=utf-8")
        if path == "/api/lab":
            if self.lab is None:
                return self._send(404, b'{"error":"no lab model; start with --lab"}')
            return self._send(200, json.dumps(self.lab.to_dict()).encode())
        if path == "/api/state":
            return self._send(200, json.dumps(self.engine.get_snapshot()).encode())
        if path == "/api/history":
            return self._history()
        if path == "/api/stream":
            return self._stream()
        self._send(404, b'{"error":"not found"}')

    def do_POST(self):
        path = self.path.split("?")[0]
        if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            return self._send(415, b'{"error":"send application/json"}')
        if path == "/api/recalibrate":
            self.engine.recalibrate()
            return self._send(200, b'{"ok":true}')
        if path.startswith("/api/posture/"):
            csi = getattr(self.engine, "csi", None)
            act = getattr(csi, "posture", None) if csi is not None else None
            prefix = "/api/posture/"
        else:
            act = getattr(self.engine, "activity", None)
            prefix = "/api/activity/"
        if act is None or not path.startswith(prefix):
            return self._send(404, b'{"error":"not found"}')
        try:
            n = min(int(self.headers.get("Content-Length") or 0), 4096)
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._send(400, b'{"error":"bad json"}')
        try:
            verb = path[len(prefix):]
            if verb == "record":
                secs = max(5.0, min(120.0, float(body.get("seconds", 20))))
                act.start_recording(str(body.get("label", "")), secs)
            elif verb == "stop":
                act.stop_recording()
            elif verb == "clear":
                act.clear(body.get("label") or None)
            else:
                return self._send(404, b'{"error":"not found"}')
        except ValueError as e:
            return self._send(400, json.dumps({"error": str(e)}).encode())
        return self._send(200, json.dumps({"trained": act.trained_labels()}).encode())

    def _serve_file(self, name, ctype):
        fp = os.path.join(_WEB_DIR, name)
        try:
            with open(fp, "rb") as f:
                self._send(200, f.read(), ctype)
        except OSError:
            self._send(404, b"missing asset")

    def _history(self):
        secs = 900
        out = {"samples": [], "events": [], "occupancy": []}
        if self.store:
            out["samples"] = [
                {"ts": ts, "energy": e, "state": s, "z": z}
                for (ts, e, s, z) in self.store.recent_samples(secs)
            ]
            out["events"] = [
                {"ts": ts, "kind": k, "detail": d}
                for (ts, k, d) in self.store.recent_events(40)
            ]
            out["occupancy"] = self.store.occupancy_by_hour(7)
        self._send(200, json.dumps(out).encode())

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.end_headers()

        q: "queue.Queue[dict]" = queue.Queue(maxsize=100)

        def listener(payload: dict):
            try:
                q.put_nowait(payload)
            except queue.Full:
                pass

        self.engine.add_listener(listener)
        # prime with current state
        try:
            self._sse_write(self.engine.get_snapshot())
        except Exception:
            pass
        try:
            last_ping = time.time()
            while True:
                try:
                    payload = q.get(timeout=1.0)
                    self._sse_write(payload)
                except queue.Empty:
                    if time.time() - last_ping > 10:
                        self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
                        last_ping = time.time()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.engine.remove_listener(listener)

    def _sse_write(self, payload: dict):
        ev = "event" if "_event" in payload else "state"
        data = json.dumps(payload)
        self.wfile.write(f"event: {ev}\ndata: {data}\n\n".encode())
        self.wfile.flush()


def make_server(engine: SensingEngine, store: Optional[Store],
                host: str = "127.0.0.1", port: int = 8731,
                lab=None) -> ThreadingHTTPServer:
    handler = type("BoundHandler", (_Handler,),
                   {"engine": engine, "store": store, "lab": lab})
    httpd = ThreadingHTTPServer((host, port), handler)
    httpd.daemon_threads = True
    return httpd
