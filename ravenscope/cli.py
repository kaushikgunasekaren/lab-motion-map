"""RavenScope command-line entry point.

Examples
--------
    raven-scope                     # auto-detect WiFi, open dashboard
    raven-scope --simulate          # preview with the physics simulator
    raven-scope --backend ping      # universal gateway-jitter fallback
    raven-scope --backend mqtt --mqtt-host 192.168.1.10   # ESP32 nodes over MQTT
                                    # (CSI nodes add breathing, through-wall
                                    #  motion and posture at /vitals)
    raven-scope --backend labsim --lab lab.desk.json   # simulated walker + CSI
    raven-scope --calibrate 45      # longer baseline learning
    raven-scope --port 9000 --no-browser
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time
import webbrowser

from .capture import select_backend
from .capture.ruview_csi import probe as probe_ruview
from .engine import SensingEngine
from .activity import ActivityClassifier
from .csi import CsiProcessor, PostureClassifier
from .labmodel import LabModel, ZoneMapper
from .server import make_server
from .state import StateConfig
from .store import Store

_BANNER = r"""
 ___                   ___
| _ \__ ___ _____ _ _ / __| __ ___ _ __  ___   WiFi Motion Radar
|   / _` \ V / -_) ' \__ \/ _/ _ \ '_ \/ -_)  no camera · no extra hardware
|_|_\__,_|\_/\___|_||_|___/\__\___/ .__/\___|  RuView "$0 / Any WiFi" tier
                                  |_|
"""


def main(argv=None) -> int:
    p = argparse.ArgumentParser(
        prog="raven-scope",
        description="Turn your laptop's WiFi into a live motion/presence radar.")
    p.add_argument("--backend", default="auto",
                   choices=["auto", "linux", "macos", "windows", "ping",
                            "simulate", "mqtt", "labsim"],
                   help="capture backend (default: auto-detect)")
    p.add_argument("--mqtt-host", default="127.0.0.1",
                   help="MQTT broker host for --backend mqtt")
    p.add_argument("--mqtt-port", type=int, default=1883)
    p.add_argument("--mqtt-topic", default="lab/csi/+/features",
                   help="topic pattern the ESP32 nodes publish to; '+' marks "
                        "the node name (default lab/csi/+/features)")
    p.add_argument("--mqtt-user", default=None)
    p.add_argument("--mqtt-password", default=None,
                   help="broker password (or set RAVENSCOPE_MQTT_PASSWORD)")
    p.add_argument("--lab", default=None, metavar="LAB.json",
                   help="lab model (room, hub, nodes, zones; JSON or YAML, either "
                        "lab.example.json or examples/lab.json style): enables "
                        "the zone map at /map and the labsim backend")
    p.add_argument("--mqtt-csi-topic", default="lab/csi/+/csi",
                   help="topic pattern for CSI frames (default lab/csi/+/csi)")
    p.add_argument("--no-csi", action="store_true",
                   help="ignore CSI frames even if the nodes send them")
    p.add_argument("--posture-model", default="posture_model.json", metavar="PATH",
                   help="where recorded posture examples are kept (see /vitals)")
    p.add_argument("--breath-window", type=float, default=30.0, metavar="S",
                   help="seconds of CSI used for each breathing estimate (default 30)")
    p.add_argument("--sim-pause", type=float, default=30.0, metavar="S",
                   help="labsim: seconds the walker stays still in each zone "
                        "(long enough for breathing; default 30)")
    p.add_argument("--sim-breath", type=float, default=15.0, metavar="BPM",
                   help="labsim: simulated breathing rate (default 15/min)")
    p.add_argument("--activity-model", default="activity_model.json",
                   metavar="PATH", help="where recorded activity examples are kept "
                   "(see /activity)")
    p.add_argument("--simulate", action="store_true",
                   help="run the built-in physics simulator (no radio needed)")
    p.add_argument("--iface", default=None, help="WiFi interface name override")
    p.add_argument("--ping-host", default=None,
                   help="host for the ping fallback (default: gateway)")
    p.add_argument("--allow-sudo", action="store_true",
                   help="macOS: permit `sudo wdutil` for faster RSSI")
    p.add_argument("--interval", type=float, default=0.4,
                   help="seconds between samples (default 0.4)")
    p.add_argument("--calibrate", type=float, default=30.0,
                   help="baseline calibration seconds (default 30)")
    p.add_argument("--db", default="ravenscope.db", help="SQLite log path")
    p.add_argument("--no-store", action="store_true", help="disable logging")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8731)
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--headless", action="store_true",
                   help="no server/UI; print state to the terminal")
    args = p.parse_args(argv)

    kind = "simulate" if args.simulate else args.backend

    print(_BANNER)
    lab = mapper = None
    if args.lab:
        try:
            lab = LabModel.load(args.lab)
        except (OSError, ValueError, KeyError) as e:
            print(f"  ✗ cannot load lab model {args.lab}: {e}", file=sys.stderr)
            return 2
        mapper = ZoneMapper(lab)
    try:
        backend = select_backend(
            kind=kind, iface=args.iface, allow_sudo=args.allow_sudo,
            ping_host=args.ping_host,
            mqtt=dict(host=args.mqtt_host, port=args.mqtt_port,
                      topic=args.mqtt_topic, username=args.mqtt_user,
                      password=args.mqtt_password
                      or os.environ.get("RAVENSCOPE_MQTT_PASSWORD"),
                      csi_topic=None if args.no_csi else args.mqtt_csi_topic),
            lab=lab,
            labsim=dict(pause_s=args.sim_pause, breath_bpm=args.sim_breath))
    except RuntimeError as e:
        print(f"  ✗ {e}", file=sys.stderr)
        return 2

    rv = probe_ruview()
    print(f"  capture backend : {backend.name} — {backend.description}")
    print(f"  RuView CSI core : {'detected v'+str(rv.version) if rv.installed else 'not installed'}")
    print(f"  sample interval : {args.interval:.2f}s   calibration: {args.calibrate:.0f}s")
    if backend.quantity == "proxy":
        print("  note            : using ping-jitter proxy (no RSSI tool found)")
    if lab:
        print(f"  lab model       : {lab.name} — {len(lab.nodes)} nodes, "
              f"{len(lab.zones)} zones")
    print()

    try:
        activity = ActivityClassifier(model_path=args.activity_model,
                                      motion_thr=StateConfig().motion_enter)
    except (OSError, ValueError) as e:
        print(f"  ✗ cannot load activity model: {e}", file=sys.stderr)
        return 2
    if activity.trained_labels():
        print(f"  activity model  : {activity.trained_labels()}")

    csi = None
    if not args.no_csi and hasattr(backend, "drain_csi"):
        try:
            posture = PostureClassifier(model_path=args.posture_model)
        except (OSError, ValueError) as e:
            print(f"  ✗ cannot load posture model: {e}", file=sys.stderr)
            return 2
        csi = CsiProcessor(window_s=args.breath_window, posture=posture, lab=lab,
                           motion_thr=StateConfig().motion_enter)
        print(f"  CSI tier        : on (breathing, through-wall motion, posture at /vitals)")
        if posture.trained_labels():
            print(f"  posture model   : {posture.trained_labels()}")
        if lab and lab.walls and lab.hub:
            tw = [l for l in (f"{n}>hub" for n in lab.nodes) if lab.crosses_wall(l)]
            print(f"  through-wall    : {', '.join(tw) or 'no node-hub link crosses a wall'}")

    store = None if args.no_store else Store(args.db)
    engine = SensingEngine(
        backend=backend, store=store, interval=args.interval,
        calibrate_seconds=args.calibrate, state_cfg=StateConfig(),
        ruview_note=rv.note, ruview_installed=rv.installed, mapper=mapper,
        activity=activity, csi=csi,
        min_floor=0.6 if backend.name == "mqtt" else 0.3)
    engine.start()

    if args.headless:
        return _headless_loop(engine)

    httpd = make_server(engine, store, host=args.host, port=args.port, lab=lab)
    url = f"http://{args.host}:{args.port}/"
    print(f"  ▶ dashboard live at  {url}")
    print(f"  ▶ activity at        {url}activity")
    if csi:
        print(f"  ▶ vitals (CSI) at    {url}vitals")
    if lab:
        print(f"  ▶ zone map at        {url}map")
    print("    (Ctrl-C to stop)\n")
    if not args.no_browser:
        threading.Timer(0.8, lambda: _open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n  stopping…")
    finally:
        httpd.shutdown()
        engine.stop()
        if store:
            store.close()
    return 0


def _open(url):
    try:
        webbrowser.open(url)
    except Exception:
        pass


def _headless_loop(engine) -> int:
    try:
        while True:
            s = engine.get_snapshot()
            bar = "█" * int(min(1.0, s.get("energy", 0)) * 30)
            cal = " [calibrating]" if s.get("calibrating") else ""
            sys.stdout.write(
                f"\r{s.get('state','?'):>7}  energy {s.get('energy',0):.3f} "
                f"|{bar:<30}| links {s.get('n_links',0)}{cal}   ")
            sys.stdout.flush()
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n  stopping…")
        engine.stop()
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
