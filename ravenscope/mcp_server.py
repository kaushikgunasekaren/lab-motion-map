"""MCP server: lets Claude (or any MCP client) ask the lab what is happening.

It is a thin, read-only client of a running RavenScope instance's HTTP API, so
it adds no state of its own and cannot change calibration or settings.

    pip install "ravenscope[mcp]"
    raven-scope --backend mqtt --lab examples/lab.json        # the sensor side
    raven-scope-mcp --url http://127.0.0.1:8731               # stdio MCP server

Everything here is passive RF sensing: it reports *where motion is* and whether
the room looks occupied. It never identifies people and does not count them.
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
        "note": ("Still people are mostly invisible to Wi-Fi sensing: STILL or "
                 "EMPTY does not prove nobody is there."),
    }


def zone_activity(s: Dict[str, Any], top: int = 5) -> Dict[str, Any]:
    zones = s.get("zones") or {}
    if not zones:
        return {"available": False,
                "reason": "No lab model loaded (start raven-scope with --lab) "
                          "or still calibrating."}
    ranked = sorted(zones.items(), key=lambda kv: kv[1], reverse=True)
    return {
        "available": True,
        "top_zone": s.get("top_zone") or None,
        "confidence": s.get("top_zone_conf", 0.0),
        "zones": [{"zone": k, "score": v} for k, v in ranked[:top] if v > 0],
        "note": "Zone-level (~2 m) likelihood of motion, 0..1. Not identity.",
    }


def node_health(s: Dict[str, Any]) -> Dict[str, Any]:
    return {"links": [{"link": l["bssid"], "rssi_dbm": l["rssi"],
                       "energy": l["energy"], "noise_floor": l["floor"],
                       "reliable": l["reliable"]} for l in s["links"]],
            "unreliable": [l["bssid"] for l in s["links"] if not l["reliable"]]}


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
