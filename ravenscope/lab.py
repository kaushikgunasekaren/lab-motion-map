"""Stored lab model and zone mapping.

The passive plan: no tags, no wearables. Everything we know about the room is
written down once in a lab file (JSON, or YAML if PyYAML is installed) and used
to turn per-link motion energy into "which zone is active".

How a link votes: a moving body perturbs a link when it is near the line
between the two radios (roughly inside the first Fresnel ellipse). For a zone
centre Z and a link with endpoints A, B the excess path is
    d = |ZA| + |ZB| - |AB|
and the link's vote for that zone is exp(-(d / width)^2). Each zone sums its
links' energy times that weight.  This is a coarse likelihood, not a position
fix: with ~8 nodes expect zone-level answers (2-3 m), never "who".

The running engine uses ravenscope/labmodel.py (heat map, /map, walls, CSI),
which also reads this module's file format; this module stays as a small
scripting API for zone votes.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

Point = Tuple[float, float]


@dataclass
class Zone:
    id: str
    center: Point
    size: float = 2.0
    walkable: bool = True


@dataclass
class LabModel:
    name: str
    width: float
    height: float
    nodes: Dict[str, Point]
    zones: List[Zone]
    doors: List[Point] = field(default_factory=list)
    # Known non-human motion sources (fans, robots): zone ids whose energy is
    # discounted by `discount` (0..1) so they don't read as occupancy.
    noisy_zones: Dict[str, float] = field(default_factory=dict)
    fresnel_width: float = 1.0  # metres of excess path that still counts

    def zone(self, zid: str) -> Optional[Zone]:
        return next((z for z in self.zones if z.id == zid), None)


def _pt(v) -> Point:
    return float(v[0]), float(v[1])


def grid_zones(width: float, height: float, size: float,
               blocked: Optional[List[str]] = None) -> List[Zone]:
    """Tile the floor with square zones named A1, A2.. (row letter, column)."""
    blocked = set(blocked or [])
    zones: List[Zone] = []
    rows = max(1, int(math.ceil(height / size)))
    cols = max(1, int(math.ceil(width / size)))
    for r in range(rows):
        for c in range(cols):
            zid = f"{chr(ord('A') + r)}{c + 1}"
            zones.append(Zone(zid, (min(width, (c + .5) * size),
                                    min(height, (r + .5) * size)),
                              size, zid not in blocked))
    return zones


def load_lab(path: str) -> LabModel:
    with open(path, "r", encoding="utf-8") as fh:
        text = fh.read()
    if path.lower().endswith((".yaml", ".yml")):
        try:
            import yaml  # type: ignore
        except ImportError as e:  # pragma: no cover
            raise RuntimeError(
                "YAML lab files need PyYAML (pip install pyyaml), or use .json"
            ) from e
        raw = yaml.safe_load(text)
    else:
        raw = json.loads(text)
    return lab_from_dict(raw)


def lab_from_dict(raw: dict) -> LabModel:
    room = raw["room"]
    w, h = float(room["width"]), float(room["height"])
    nodes = {k: _pt(v) for k, v in raw["nodes"].items()}
    for k, (x, y) in nodes.items():
        if not (-0.01 <= x <= w + 0.01 and -0.01 <= y <= h + 0.01):
            raise ValueError(f"node {k} at ({x},{y}) is outside the room")
    if "zones" in raw and isinstance(raw["zones"], list):
        zones = [Zone(z["id"], _pt(z["center"]), float(z.get("size", 2.0)),
                      bool(z.get("walkable", True))) for z in raw["zones"]]
    else:
        g = raw.get("zones", {}) or {}
        zones = grid_zones(w, h, float(g.get("size", 2.0)), g.get("blocked"))
    return LabModel(
        name=raw.get("name", "lab"), width=w, height=h, nodes=nodes,
        zones=zones, doors=[_pt(d) for d in raw.get("doors", [])],
        noisy_zones={k: float(v) for k, v in
                     (raw.get("noisy_zones") or {}).items()},
        fresnel_width=float(raw.get("fresnel_width", 1.0)))


def _dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def link_endpoints(link_id: str, lab: LabModel) -> Optional[Tuple[Point, Point]]:
    """Resolve an mqtt link id like 'w1>hub' to two positions, or None."""
    if ">" not in link_id:
        return None
    a, b = link_id.split(">", 1)
    if a in lab.nodes and b in lab.nodes:
        return lab.nodes[a], lab.nodes[b]
    return None


def zone_weight(zone: Zone, a: Point, b: Point, width: float) -> float:
    d = _dist(zone.center, a) + _dist(zone.center, b) - _dist(a, b)
    return math.exp(-((d / max(width, 1e-6)) ** 2))


def zone_energies(link_energy: Dict[str, float], lab: LabModel
                  ) -> Dict[str, float]:
    """Map {link_id: energy 0..1} to {zone_id: score 0..1}.

    Unknown links (not in the lab file) are ignored. Scores are the weighted
    mean of link energy, so they stay in 0..1 and a zone only scores high when
    the links that actually pass near it are all active.
    """
    out: Dict[str, float] = {}
    ends = {lid: link_endpoints(lid, lab) for lid in link_energy}
    for z in lab.zones:
        if not z.walkable:
            out[z.id] = 0.0
            continue
        num = den = 0.0
        for lid, e in link_energy.items():
            ab = ends[lid]
            if ab is None:
                continue
            w = zone_weight(z, ab[0], ab[1], lab.fresnel_width)
            num += w * e
            den += w
        s = num / den if den > 1e-9 else 0.0
        s *= 1.0 - max(0.0, min(1.0, lab.noisy_zones.get(z.id, 0.0)))
        out[z.id] = round(s, 3)
    return out


def top_zone(scores: Dict[str, float], min_score: float = 0.15
             ) -> Tuple[str, float]:
    """Best zone and a confidence (its share of total score). '' if quiet."""
    if not scores:
        return "", 0.0
    zid = max(scores, key=lambda k: scores[k])
    if scores[zid] < min_score:
        return "", 0.0
    total = sum(scores.values()) or 1.0
    return zid, round(scores[zid] / total, 3)
