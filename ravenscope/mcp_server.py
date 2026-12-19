"""MCP server: lets Claude (or any MCP client) ask the lab what is happening.

It is a thin, read-only client of a running RavenScope instance's HTTP API, so
it adds no state of its own and cannot change calibration or settings.

    pip install "ravenscope[mcp]"
    raven-scope --backend mqtt --lab examples/lab.json        # the sensor side
    raven-scope-mcp --url http://127.0.0.1:8731               # stdio MCP server

Everything here is passive RF sensing: it reports *where motion is* and whether
the room looks occupied. It never identifies people and does not count them.
With CSI nodes it can also report a still person's presence, breathing rate
and trained posture class (``get_vitals``).
"""

from __future__ import annotations

import argparse
import json
import os
import urllib.request
from typing import Any, Dict

BASE = os.environ.get("RAVENSCOPE_URL", "http://127.0.0.1:8731")


def _get(path: str, base: str | None = None) -> Dict[str, Any]:
    with urllib.request.urlopen((base or BASE).rstrip("/") + path, timeout=5) as r:
        return json.load(r)


# -- pure helpers (unit-testable without a server) ---------------------------

def room_state(s: Dict[str, Any]) -> Dict[str, Any]:
    return {
        "state": s["state"],            # EMPTY / STILL / MOTION / ACTIVE
        "occupied_likely": s["state"] in ("MOTION", "ACTIVE"),
        "energy": s["energy"],
        "calibrating": s["calibrating"],
        "seconds_in_state": s["dwell"],
        "links": s["n_links"],
        "reliable_links": s["n_reliable"],
        "note": ("Without CSI nodes still people are mostly invisible to Wi-Fi "
                 "sensing: STILL or EMPTY does not prove nobody is there."),
        **({"occupancy_note": s["occupancy_note"]} if s.get("occupancy_note") else {}),
    }


def zone_activity(s: Dict[str, Any], top: int = 5) -> Dict[str, Any]:
    zones = s.get("zones") or {}
    if isinstance(zones, list):          # labmodel snapshot: [{"name", "score"}, ...]
        zones = {z["name"]: z["score"] for z in zones}
    if not zones:
        return {"available": False,
                "reason": "No lab model loaded (start raven-scope with --lab) "
                          "or still calibrating."}
    ranked = sorted(zones.items(), key=lambda kv: kv[1], reverse=True)
    return {
        "available": True,
        "top_zone": s.get("top_zone") or s.get("zone") or None,
        "confidence": s.get("top_zone_conf", s.get("zone_conf", 0.0)),
        "zones": [{"zone": k, "score": v} for k, v in ranked[:top] if v > 0],
        "note": "Zone-level (~2 m) likelihood of motion, 0..1. Not identity.",
    }


def node_health(s: Dict[str, Any]) -> Dict[str, Any]:
    return {"links": [{"link": l["bssid"], "rssi_dbm": l["rssi"],
                       "energy": l["energy"], "noise_floor": l["floor"],
                       "reliable": l["reliable"]} for l in s["links"]],
            "unreliable": [l["bssid"] for l in s["links"] if not l["reliable"]],
            **({"csi_links": [{"link": l["link"], "frames_per_s": l["rate"],
                               "through_wall": l["through_wall"]}
                              for l in (s.get("csi") or {}).get("links", [])]}
               if (s.get("csi") or {}).get("live") else {})}


def vitals(s: Dict[str, Any]) -> Dict[str, Any]:
    c = s.get("csi") or {}
    if not c.get("live"):
        return {"available": False,
                "reason": "No CSI frames: the nodes need the CSI firmware build."}
    b, p = c.get("breathing") or {}, c.get("posture") or {}
    return {
        "available": True,
        "presence": c.get("presence"),          # empty / still / still (breathing) / moving
        "through_wall_motion": c.get("through_wall", False),
        "breathing_per_min": b.get("bpm") if b.get("status") == "ok" else None,
        "breathing_status": b.get("status"),
        "posture": p.get("label") or None,      # trained class, not a skeleton
        "posture_status": p.get("status"),
        "note": ("Breathing is read only from a still person near a link; posture "
                 "is a classifier trained on this room. Neither identifies anyone."),
    }


# -- MCP wiring --------------------------------------------------------------

def build_server(base: str | None = None):
    from mcp.server.fastmcp import FastMCP  # optional dependency

    mcp = FastMCP("ravenscope-lab")

    @mcp.tool()
    def get_room_state() -> dict:
        """Overall lab state (EMPTY/STILL/MOTION/ACTIVE) and whether it looks occupied."""
        return room_state(_get("/api/state", base))

    @mcp.tool()
    def get_zone_activity(top: int = 5) -> dict:
        """Which lab zones currently show motion (coarse, anonymous)."""
        return zone_activity(_get("/api/state", base), top)

    @mcp.tool()
    def get_node_health() -> dict:
        """Per-link signal level, noise floor and reliability for the ESP32 nodes."""
        return node_health(_get("/api/state", base))

    @mcp.tool()
    def get_vitals() -> dict:
        """CSI tier: still-person presence, breathing rate, through-wall motion, posture class."""
        return vitals(_get("/api/state", base))

    @mcp.tool()
    def get_recent_events(limit: int = 20) -> dict:
        """Recent state transitions and anomalies (needs the RavenScope store)."""
        ev = _get("/api/history", base).get("events", [])
        return {"events": ev[-max(1, min(limit, 100)):]}

    return mcp


def main() -> None:
    p = argparse.ArgumentParser(description="RavenScope lab MCP server (stdio)")
    p.add_argument("--url", default=BASE, help="RavenScope base URL")
    a = p.parse_args()
    build_server(a.url).run()


if __name__ == "__main__":
    main()
