"""Lab model and zone mapper.

The lab model says where things are: the room outline, the hub router, each
ESP32 node and the named zones people care about ("bench A", "door", ...).
It is a small JSON file (stdlib only, no YAML dependency):

    {
      "name": "Robotics lab",
      "room":  {"width": 10.0, "height": 7.0},          # metres
      "hub":   {"x": 5.0, "y": 3.5},
      "nodes": {"w1": {"x": 0.5, "y": 0.5}, ...},
      "zones": [{"name": "Bench A", "x0": 0, "y0": 0, "x1": 3, "y1": 3.5}, ...],
      "walls": [{"x0": 6.0, "y0": 0.0, "x1": 6.0, "y1": 7.0}]   # optional
    }

The format of ravenscope/lab.py (examples/lab.json) is read too: points as
[x, y], the router as a node named "hub", zones as a grid spec
{"size": 2, "blocked": [...]} or a list of {"id", "center", "size"}, plus
"doors", "noisy_zones" (zone -> discount 0..1 for fans, robots...) and
"fresnel_width" (used as the mapper's link width). YAML needs PyYAML.

Walls are optional line segments. A link whose straight line crosses one is
a through-wall link: the CSI page labels detections on it as through-wall.

Zone mapping uses the radio tomographic imaging idea: a body mostly disturbs a
link when it stands inside the thin ellipse around the straight line between
the two radios. Each link's motion energy is spread over the floor cells near
its line, weighted by how close each cell is to that line, then normalised by
how many links cover the cell. The result is a coarse heat map. Each zone's
score is the mean heat over its cells.

This replaces RavenScope's order-based left/centre/right guess when a lab
model is given. It is still coarse: with RSSI and a few links, expect the
right zone for one walker, not a position.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass
class Zone:
    name: str
    x0: float
    y0: float
    x1: float
    y1: float

    def contains(self, x: float, y: float) -> bool:
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1


@dataclass
class LabModel:
    name: str
    width: float
    height: float
    hub: Optional[Tuple[float, float]]     # None in a layout-only file
    nodes: Dict[str, Tuple[float, float]]
    zones: List[Zone] = field(default_factory=list)
    walls: List[Tuple[Tuple[float, float], Tuple[float, float]]] = field(default_factory=list)
    floorplan: Optional[dict] = None      # from tools/usd_to_lab.py: {"cell": m, "rows": [...]}
    doors: List[Tuple[float, float]] = field(default_factory=list)
    noisy_zones: Dict[str, float] = field(default_factory=dict)   # zone -> discount 0..1
    fresnel_width: Optional[float] = None                         # mapper link width (m)
    frame: Optional[dict] = None          # tools/usd_to_lab.py: how room coords relate to the scan's

    @classmethod
    def from_dict(cls, d: dict) -> "LabModel":
        room = d.get("room") or {}
        width = float(room["width"])
        height = float(room["height"])
        if width <= 0 or height <= 0:
            raise ValueError("room width and height must be positive")

        def point(p, what):
            if isinstance(p, dict):
                x, y = float(p["x"]), float(p["y"])
            else:                                     # [x, y] (ravenscope/lab.py format)
                x, y = float(p[0]), float(p[1])
            if not (-0.01 <= x <= width + 0.01 and -0.01 <= y <= height + 0.01):
                raise ValueError(f"{what} at ({x}, {y}) is outside the room")
            return (min(max(x, 0.0), width), min(max(y, 0.0), height))

        raw_nodes = dict(d.get("nodes") or {})
        layout_only = bool(d.get("layout_only"))
        if d.get("hub") is not None:
            hub = point(d["hub"], "hub")
            raw_nodes.pop("hub", None)
        elif "hub" in raw_nodes:
            hub = point(raw_nodes.pop("hub"), "hub")
        elif layout_only:
            hub = None                                # router not placed yet
        else:
            raise ValueError("lab model needs a hub (router) position")
        nodes = {str(k): point(v, f"node {k}") for k, v in raw_nodes.items()}
        if not nodes and not layout_only:
            raise ValueError("lab model needs at least one node "
                             "(or \"layout_only\": true for a floor plan without boards)")
        zones = []
        zspec = d.get("zones") or []
        if isinstance(zspec, dict):                   # grid: {"size": 2, "blocked": [...]}
            size = float(zspec.get("size", 2.0))
            blocked = set(zspec.get("blocked") or [])
            rows, cols = max(1, math.ceil(height / size)), max(1, math.ceil(width / size))
            for r in range(rows):
                for c in range(cols):
                    zid = f"{chr(ord('A') + r)}{c + 1}"
                    if zid not in blocked:
                        zones.append(Zone(zid, c * size, r * size,
                                          min(width, (c + 1) * size), min(height, (r + 1) * size)))
        else:
            for z in zspec:
                if "center" in z:                     # {"id", "center": [x, y], "size"}
                    if not z.get("walkable", True):
                        continue
                    cx, cy = float(z["center"][0]), float(z["center"][1])
                    h = float(z.get("size", 2.0)) / 2
                    zones.append(Zone(str(z.get("id", z.get("name"))), max(0.0, cx - h),
                                      max(0.0, cy - h), min(width, cx + h), min(height, cy + h)))
                    continue
                x0, x1 = sorted((float(z["x0"]), float(z["x1"])))
                y0, y1 = sorted((float(z["y0"]), float(z["y1"])))
                zones.append(Zone(str(z["name"]), x0, y0, x1, y1))
        walls = []
        for w in d.get("walls") or []:
            a = (float(w["x0"]), float(w["y0"]))
            b = (float(w["x1"]), float(w["y1"]))
            if a == b:
                raise ValueError("a wall needs two different end points")
            walls.append((a, b))
        fp = d.get("floorplan")
        if fp is not None:
            if not (isinstance(fp, dict) and float(fp.get("cell", 0)) > 0
                    and isinstance(fp.get("rows"), list)
                    and all(isinstance(r, str) for r in fp["rows"])):
                raise ValueError("floorplan needs a positive 'cell' and a list of row strings")
            fp = {"cell": float(fp["cell"]), "rows": fp["rows"]}
        doors = [point(p, "door") for p in d.get("doors") or []]
        noisy = {str(k): max(0.0, min(1.0, float(v))) for k, v in (d.get("noisy_zones") or {}).items()}
        fw = d.get("fresnel_width")
        fw = float(fw) if fw is not None else None
        if fw is not None and fw <= 0:
            raise ValueError("fresnel_width must be positive")
        frame = d.get("frame")
        if frame is not None:
            if not (isinstance(frame, dict) and isinstance(frame.get("offset"), list)
                    and len(frame["offset"]) == 2):
                raise ValueError("frame needs 'rotation_deg' and a two-value 'offset'")
            frame = {"source": str(frame.get("source", "")),
                     "rotation_deg": float(frame.get("rotation_deg", 0.0)),
                     "offset": [float(frame["offset"][0]), float(frame["offset"][1])]}
        return cls(str(d.get("name", "Lab")), width, height, hub, nodes, zones, walls, fp,
                   doors, noisy, fw, frame)

    @classmethod
    def load(cls, path: str) -> "LabModel":
        with open(path, "r", encoding="utf-8") as f:
            text = f.read()
        if path.lower().endswith((".yaml", ".yml")):
            try:
                import yaml  # type: ignore
            except ImportError as e:
                raise ValueError("YAML lab files need PyYAML (pip install pyyaml), or use .json") from e
            return cls.from_dict(yaml.safe_load(text))
        return cls.from_dict(json.loads(text))

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "room": {"width": self.width, "height": self.height},
            "hub": {"x": self.hub[0], "y": self.hub[1]} if self.hub else None,
            "nodes": {k: {"x": x, "y": y} for k, (x, y) in self.nodes.items()},
            "zones": [{"name": z.name, "x0": z.x0, "y0": z.y0,
                       "x1": z.x1, "y1": z.y1} for z in self.zones],
            "walls": [{"x0": a[0], "y0": a[1], "x1": b[0], "y1": b[1]}
                      for a, b in self.walls],
            **({"floorplan": self.floorplan} if self.floorplan else {}),
            **({"doors": [{"x": x, "y": y} for x, y in self.doors]} if self.doors else {}),
            **({"noisy_zones": self.noisy_zones} if self.noisy_zones else {}),
            **({"fresnel_width": self.fresnel_width} if self.fresnel_width else {}),
            **({"layout_only": True} if self.hub is None or not self.nodes else {}),
            **({"frame": self.frame} if self.frame else {}),
        }

    def link_ends(self, link: str) -> Optional[Tuple[Tuple[float, float], Tuple[float, float]]]:
        """Endpoints of a backend link name such as ``w1>hub`` or ``w1>w2``."""
        a, _, b = link.partition(">")
        pa = self.nodes.get(a) or (self.hub if a == "hub" else None)
        pb = self.nodes.get(b) or (self.hub if b == "hub" else None)
        if pa is None or pb is None or pa == pb:
            return None
        return pa, pb

    def crosses_wall(self, link: str) -> bool:
        """True if the straight line of `link` (e.g. ``w1>hub``) crosses a wall."""
        ends = self.link_ends(link)
        if ends is None:
            return False
        return any(segments_cross(ends[0], ends[1], a, b) for a, b in self.walls)


def segments_cross(p1, p2, q1, q2) -> bool:
    """Proper intersection of segments p1-p2 and q1-q2 (touching at an end
    point does not count, so a node mounted on a wall is not 'through' it)."""
    def orient(a, b, c):
        v = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        return 0 if abs(v) < 1e-12 else (1 if v > 0 else -1)
    o1, o2 = orient(p1, p2, q1), orient(p1, p2, q2)
    o3, o4 = orient(q1, q2, p1), orient(q1, q2, p2)
    return o1 * o2 < 0 and o3 * o4 < 0


def excess_path(px: float, py: float, a: Tuple[float, float], b: Tuple[float, float]) -> float:
    """How much longer the path a -> p -> b is than a -> b (metres).

    Zero on the line between the radios; constant on each ellipse around it.
    """
    d_ab = math.hypot(b[0] - a[0], b[1] - a[1])
    return math.hypot(px - a[0], py - a[1]) + math.hypot(px - b[0], py - b[1]) - d_ab


class ZoneMapper:
    """Turns per-link motion energy into a floor heat map and zone scores."""

    def __init__(self, model: LabModel, cell: float = 0.25, width: Optional[float] = None,
                 min_score: float = 0.15):
        """
        cell      : grid cell size in metres.
        width     : excess path length (m) at which a link's weight falls to
                    about 37 %. Bigger spreads each link over a wider band.
        min_score : below this, no zone is named as the hot zone.
        """
        self.model = model
        self.cell = cell
        self.width = width if width is not None else (model.fresnel_width or 0.6)
        self.min_score = min_score
        self.nx = max(1, int(math.ceil(model.width / cell)))
        self.ny = max(1, int(math.ceil(model.height / cell)))
        self._centres = [((i + 0.5) * model.width / self.nx,
                          (j + 0.5) * model.height / self.ny)
                         for j in range(self.ny) for i in range(self.nx)]
        self._weights: Dict[str, Optional[List[float]]] = {}
        self._zone_cells: List[List[int]] = []
        for z in model.zones:
            idx = [k for k, (x, y) in enumerate(self._centres) if z.contains(x, y)]
            if not idx:      # zone smaller than a cell: use the nearest cell
                cx, cy = (z.x0 + z.x1) / 2, (z.y0 + z.y1) / 2
                idx = [min(range(len(self._centres)),
                           key=lambda k: math.hypot(self._centres[k][0] - cx,
                                                    self._centres[k][1] - cy))]
            self._zone_cells.append(idx)

    def _link_weights(self, link: str) -> Optional[List[float]]:
        if link not in self._weights:
            ends = self.model.link_ends(link)
            if ends is None:
                self._weights[link] = None
            else:
                a, b = ends
                self._weights[link] = [
                    math.exp(-excess_path(x, y, a, b) / self.width)
                    for (x, y) in self._centres]
        return self._weights[link]

    def known_links(self, links) -> List[str]:
        return [l for l in links if self._link_weights(l) is not None]

    def heat(self, energies: Dict[str, float]) -> List[float]:
        """Per-cell heat, row by row (y), ``nx`` cells per row.

        Each cell gets the weighted mean energy of the links that pass near
        it. Cells that no link covers stay at zero rather than inheriting a
        far-away link's energy.
        """
        n = len(self._centres)
        num = [0.0] * n
        den = [0.0] * n
        for link, e in energies.items():
            w = self._link_weights(link)
            if w is None:
                continue
            e = max(0.0, float(e))
            for k in range(n):
                wk = w[k]
                if wk > 1e-3:
                    num[k] += wk * e
                    den[k] += wk
        # den >= 1 near a link; damp cells only grazed by a link's tail
        return [num[k] / max(den[k], 1.0) if den[k] > 0 else 0.0 for k in range(n)]

    def zone_scores(self, heat: List[float]) -> List[float]:
        noisy = self.model.noisy_zones
        return [sum(heat[k] for k in idx) / len(idx) * (1.0 - noisy.get(z.name, 0.0))
                for z, idx in zip(self.model.zones, self._zone_cells)]

    def locate(self, energies: Dict[str, float]) -> dict:
        """Heat map, zone scores and the hottest zone for one tick."""
        heat = self.heat(energies)
        scores = self.zone_scores(heat)
        hot, conf = "", 0.0
        if scores:
            i = max(range(len(scores)), key=lambda k: scores[k])
            total = sum(scores)
            if scores[i] >= self.min_score and total > 0:
                hot, conf = self.model.zones[i].name, scores[i] / total
        peak = max(range(len(heat)), key=lambda k: heat[k]) if heat else -1
        return {
            "zone": hot,
            "zone_conf": round(conf, 2),
            "zones": [{"name": z.name, "score": round(s, 3)}
                      for z, s in zip(self.model.zones, scores)],
            "heat": [round(h, 3) for h in heat],
            "grid": [self.nx, self.ny],
            "peak": list(self._centres[peak]) if peak >= 0 and heat[peak] > 0 else None,
        }
