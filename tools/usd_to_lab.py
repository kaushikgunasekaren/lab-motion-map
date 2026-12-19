"""Build a RavenScope lab model from a USD scan of the room (e.g. lab_env.usda).

The scan is expected to look like the robot-dog lidar exports: a voxel mesh of
obstacles (0.1 m cubes, any prim name containing "obstacle"), optionally raw
"scan_points", a "floor" mesh, Z up, metres. From it this script makes:

  * the room: the scan's extent, straightened (the dominant wall angle is
    estimated and rotated away so the walls are axis-aligned),
  * walls: the room's outline, fitted as a rectangle to the occupied cells,
    so a node placed outside it gives through-wall links on /vitals,
  * zones: clusters of furniture-height obstacles (benches, shelves), named
    "Area 1", "Area 2", ... from the largest; rename them in the JSON,
  * a coarse floor plan (0.2 m cells) that /map draws under the heat map.

The router and the boards are not in a scan. Give their positions in the
scan's own coordinates (the same metres you see in Isaac Sim):

    python tools/usd_to_lab.py ~/Downloads/lab_env.usda -o lab.scan.json \\
        --hub 3.2,10.5 --node w1=-5.8,2.0 --node w2=12.9,2.0

or add prims named "hub" / "router" and "w1", "w2", ... with a translate to
the USD, and they are picked up. Extra walls (e.g. a partition the scan
missed) can be added with --wall x0,y0,x1,y1, also in scan coordinates.

Stdlib only; reads .usda (text) files. Convert binary .usd/.usdc first with
`usdcat in.usd -o out.usda`.
"""

from __future__ import annotations

import argparse
import os
import json
import math
import re
import sys
import zlib
import struct
from collections import defaultdict
from typing import Dict, List, Optional, Tuple

Point = Tuple[float, float, float]

_NUM = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"
_TRIPLE = re.compile(r"\(\s*(%s)\s*,\s*(%s)\s*,\s*(%s)\s*\)" % (_NUM, _NUM, _NUM))
_PRIM = re.compile(r'def\s+(\w+)\s+"([^"]+)"')


# ---------------------------------------------------------------------------
# USDA reading
# ---------------------------------------------------------------------------
def read_prims(text: str) -> List[dict]:
    """Top-level-ish prims with their type, name and body text (good enough
    for flat exports like the scan files; nested prims appear on their own)."""
    prims = []
    hits = list(_PRIM.finditer(text))
    for i, m in enumerate(hits):
        end = hits[i + 1].start() if i + 1 < len(hits) else len(text)
        prims.append({"type": m.group(1), "name": m.group(2), "body": text[m.end():end]})
    return prims


def points_of(body: str, attr: str = "points") -> List[Point]:
    m = re.search(r"point3f\[\]\s+%s\s*=\s*\[(.*?)\]" % re.escape(attr), body, re.S)
    if not m:
        return []
    return [(float(a), float(b), float(c)) for a, b, c in _TRIPLE.findall(m.group(1))]


def translate_of(body: str) -> Optional[Tuple[float, float]]:
    m = re.search(r"xformOp:translate\s*=\s*" + _TRIPLE.pattern, body)
    return (float(m.group(1)), float(m.group(2))) if m else None


def meters_per_unit(text: str) -> float:
    m = re.search(r"metersPerUnit\s*=\s*(%s)" % _NUM, text)
    return float(m.group(1)) if m else 1.0


# ---------------------------------------------------------------------------
# geometry
# ---------------------------------------------------------------------------
def rot(p, ang):
    c, s = math.cos(ang), math.sin(ang)
    return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)


def _pct(v, q):
    s = sorted(v)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def best_angle(xy: List[Tuple[float, float]], span_deg: float = 45.0, step: float = 0.25) -> float:
    """Rotation (radians) that makes the occupied cells' trimmed bounding box
    smallest, i.e. lines the walls up with the axes."""
    best, best_a = None, 0.0
    a = -span_deg
    while a <= span_deg + 1e-9:
        r = math.radians(a)
        pts = [rot(p, r) for p in xy]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        area = (_pct(xs, 0.99) - _pct(xs, 0.01)) * (_pct(ys, 0.99) - _pct(ys, 0.01))
        if best is None or area < best - 1e-9:
            best, best_a = area, r
        a += step
    return best_a


def components(cells: set) -> List[set]:
    seen, out = set(), []
    for c in cells:
        if c in seen:
            continue
        comp, stack = set(), [c]
        seen.add(c)
        while stack:
            x, y = stack.pop()
            comp.add((x, y))
            for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n = (x + d[0], y + d[1])
                if n in cells and n not in seen:
                    seen.add(n)
                    stack.append(n)
        out.append(comp)
    return out


# ---------------------------------------------------------------------------
# conversion
# ---------------------------------------------------------------------------
def convert(text: str, name: str = "Lab (from scan)", hub=None, nodes=None, walls_extra=None,
            cell: float = 0.1, furniture_z: float = 0.6, tall_z: float = 1.7,
            min_zone_m2: float = 1.0, max_zones: int = 12, plan_cell: float = 0.2,
            inset: float = 1.0, grow: int = 1, max_zone_frac: float = 0.25,
            extent_margin: float = 1.5,
            source: str = "", allow_layout_only: bool = False) -> Tuple[dict, dict]:
    """Returns (lab model dict, debug info)."""
    mpu = meters_per_unit(text)
    prims = read_prims(text)

    # obstacle samples: voxel mesh face centres, else raw scan points
    samples: List[Point] = []
    for p in prims:
        if p["type"] == "Mesh" and "obstacle" in p["name"].lower():
            pts = points_of(p["body"])
            m = re.search(r"int\[\]\s+faceVertexCounts\s*=\s*\[(.*?)\]", p["body"], re.S)
            counts = [int(v) for v in m.group(1).split(",")] if m else []
            i = 0
            for n in counts or [4] * (len(pts) // 4):
                q = pts[i:i + n]
                i += n
                if q:
                    samples.append(tuple(sum(c[k] for c in q) / len(q) for k in range(3)))
    if not samples:
        for p in prims:
            if p["type"] == "Points":
                samples += points_of(p["body"])
    if not samples:
        raise ValueError("no obstacle mesh or scan points found in the USD")
    samples = [(x * mpu, y * mpu, z * mpu) for x, y, z in samples]

    # markers in the USD
    markers: Dict[str, Tuple[float, float]] = {}
    for p in prims:
        t = translate_of(p["body"])
        if t is None:
            continue
        key = p["name"].lower()
        if key in ("hub", "router") or re.fullmatch(r"w\d+", key):
            markers["hub" if key == "router" else key] = (t[0] * mpu, t[1] * mpu)
    hub = hub or markers.get("hub")
    nodes = dict(nodes or {})
    for k, v in markers.items():
        if k != "hub":
            nodes.setdefault(k, v)
    layout_only = hub is None or not nodes
    if layout_only and not allow_layout_only:
        raise ValueError("the scan has no router or board positions: pass --hub X,Y and "
                         "--node w1=X,Y ... (scan coordinates), add prims named "
                         "'hub' and 'w1', 'w2' ... to the USD, or use --layout-only")

    # height span per cell (scan frame)
    span: Dict[Tuple[int, int], List[float]] = defaultdict(lambda: [1e9, -1e9])
    for x, y, z in samples:
        c = span[(math.floor(x / cell + 1e-6), math.floor(y / cell + 1e-6))]
        c[0] = min(c[0], z)
        c[1] = max(c[1], z)
    occ = [((i + 0.5) * cell, (j + 0.5) * cell) for (i, j) in span]

    ang = best_angle(occ)

    # room frame: rotated by ang, shifted so the extent starts at (0, 0)
    def to_room_raw(p):
        return rot(p, ang)
    occ_r = [to_room_raw(p) for p in occ]
    extra_pts = ([to_room_raw(hub)] if hub else []) + [to_room_raw(v) for v in nodes.values()]
    # extent: the room outline plus a margin (stray returns far outside are
    # dropped), grown to include any router or board placed beyond it
    oxs, oys = [p[0] for p in occ_r], [p[1] for p in occ_r]
    bx0, bx1 = _pct(oxs, 0.01) - extent_margin, _pct(oxs, 0.99) + extent_margin
    by0, by1 = _pct(oys, 0.01) - extent_margin, _pct(oys, 0.99) + extent_margin
    xs = [bx0, bx1] + [p[0] for p in extra_pts]
    ys = [by0, by1] + [p[1] for p in extra_pts]
    margin = 0.3
    ox, oy = min(xs) - margin, min(ys) - margin
    width, height = max(xs) + margin - ox, max(ys) + margin - oy

    # /map draws y downwards; flip so the map looks like a top view of the scan
    def to_room(p):
        q = rot(p, ang)
        return (round(q[0] - ox, 3), round(height - (q[1] - oy), 3))

    # walls: the room outline, a rectangle through the 1st/99th percentile of occupied cells
    rx = [p[0] - ox for p in occ_r]
    ry = [height - (p[1] - oy) for p in occ_r]
    wx0, wx1 = round(_pct(rx, 0.01), 2), round(_pct(rx, 0.99), 2)
    wy0, wy1 = round(_pct(ry, 0.01), 2), round(_pct(ry, 0.99), 2)
    walls = [((wx0, wy0), (wx1, wy0)), ((wx1, wy0), (wx1, wy1)),
             ((wx1, wy1), (wx0, wy1)), ((wx0, wy1), (wx0, wy0))]
    for w in walls_extra or []:
        walls.append((to_room(w[0]), to_room(w[1])))

    # floor plan and zones on a coarse grid in the room frame
    nx, ny = int(math.ceil(width / plan_cell)), int(math.ceil(height / plan_cell))
    plan = [["."] * nx for _ in range(ny)]
    furn = set()
    for (i, j), (lo, hi) in span.items():
        x, y = to_room(((i + 0.5) * cell, (j + 0.5) * cell))
        gx, gy = int(x / plan_cell), int(y / plan_cell)
        if not (0 <= gx < nx and 0 <= gy < ny):
            continue
        kind = "W" if hi >= tall_z else ("f" if hi >= furniture_z else "o")
        rank = ".ofW"
        if rank.index(kind) > rank.index(plan[gy][gx]):
            plan[gy][gx] = kind
        # zones only from furniture well inside the outline
        if hi >= furniture_z and wx0 + inset < x < wx1 - inset and wy0 + inset < y < wy1 - inset:
            furn.add((gx, gy))
    grown = set()
    for gx, gy in furn:                                  # close small gaps between pieces
        for dx in range(-grow, grow + 1):
            for dy in range(-grow, grow + 1):
                grown.add((gx + dx, gy + dy))
    interior = (wx1 - wx0) * (wy1 - wy0)

    def bbox_area(comp):
        bw = (max(c[0] for c in comp) - min(c[0] for c in comp) + 1) * plan_cell
        bh = (max(c[1] for c in comp) - min(c[1] for c in comp) + 1) * plan_cell
        return bw * bh

    comps = []
    for comp in components(grown):
        if bbox_area(comp) > max_zone_frac * interior:
            # pieces joined through clutter: split on the raw (ungrown) cells
            comps += components(comp & furn)
        else:
            comps.append(comp)
    zones = []
    for comp in comps:
        area = len(comp) * plan_cell ** 2
        if area < min_zone_m2:
            continue
        if bbox_area(comp) > max_zone_frac * interior:
            continue                                     # still a catch-all blob, not a zone
        core = comp & furn or comp                       # box the furniture, not the grown halo
        gx = [c[0] for c in core]
        gy = [c[1] for c in core]
        zones.append((area, (max(0.0, min(gx) * plan_cell), max(0.0, min(gy) * plan_cell),
                             min(width, (max(gx) + 1) * plan_cell),
                             min(height, (max(gy) + 1) * plan_cell))))
    zones.sort(key=lambda z: -z[0])
    zones = zones[:max_zones]

    lab = {
        "name": name,
        "room": {"width": round(width, 2), "height": round(height, 2)},
        "hub": dict(zip("xy", to_room(hub))) if hub else None,
        **({"layout_only": True} if layout_only else {}),
        "nodes": {k: dict(zip("xy", to_room(v))) for k, v in sorted(nodes.items())},
        "zones": [{"name": f"Area {i + 1}", "x0": round(b[0], 2), "y0": round(b[1], 2),
                   "x1": round(b[2], 2), "y1": round(b[3], 2)} for i, (_, b) in enumerate(zones)],
        "walls": [{"x0": a[0], "y0": a[1], "x1": b[0], "y1": b[1]} for a, b in walls],
        "floorplan": {"cell": plan_cell, "rows": ["".join(r) for r in plan],
                      "legend": {"W": "tall (walls, shelving)", "f": "furniture height",
                                 "o": "low obstacle", ".": "open"}},
        "frame": {"source": source, "rotation_deg": round(math.degrees(ang), 2),
                  "offset": [round(ox, 3), round(oy, 3)],
                  "note": "room x = rx - offset_x, room y = height - (ry - offset_y), "
                          "where (rx, ry) = scan (x, y) rotated by rotation_deg"},
    }
    info = {"samples": len(samples), "cells": len(span), "angle_deg": math.degrees(ang),
            "markers": markers, "outline": (wx0, wy0, wx1, wy1)}
    return lab, info


def write_png(lab: dict, path: str, scale: int = 4) -> None:
    """Preview: floor plan, walls (amber), zones (outlined), hub and nodes."""
    fp = lab["floorplan"]
    rows, pc = fp["rows"], fp["cell"]
    ny, nx = len(rows), len(rows[0])
    W, H = nx * scale, ny * scale
    img = [[[18, 20, 26] for _ in range(W)] for _ in range(H)]
    col = {"W": (255, 194, 74), "f": (106, 168, 255), "o": (70, 80, 95)}

    def px(x, y, c):
        if 0 <= x < W and 0 <= y < H:
            img[y][x] = list(c)

    for gy, row in enumerate(rows):
        for gx, ch in enumerate(row):
            if ch in col:
                for dy in range(scale):
                    for dx in range(scale):
                        px(gx * scale + dx, gy * scale + dy, col[ch])

    def line(a, b, c, w=1):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) / pc * scale) + 1
        for i in range(n + 1):
            x = a[0] + (b[0] - a[0]) * i / n
            y = a[1] + (b[1] - a[1]) * i / n
            for d in range(-w, w + 1):
                for e in range(-w, w + 1):
                    px(int(x / pc * scale) + d, int(y / pc * scale) + e, c)

    for z in lab["zones"]:
        for a, b in (((z["x0"], z["y0"]), (z["x1"], z["y0"])), ((z["x1"], z["y0"]), (z["x1"], z["y1"])),
                     ((z["x1"], z["y1"]), (z["x0"], z["y1"])), ((z["x0"], z["y1"]), (z["x0"], z["y0"]))):
            line(a, b, (47, 227, 207), 0)
    for w in lab["walls"]:
        line((w["x0"], w["y0"]), (w["x1"], w["y1"]), (255, 107, 133), 1)
    hub = (lab["hub"]["x"], lab["hub"]["y"]) if lab.get("hub") else None
    if hub:
        for n in lab["nodes"].values():
            line((n["x"], n["y"]), hub, (244, 247, 251), 0)
    marks = ([(hub, (255, 255, 255))] if hub else []) + \
        [((n["x"], n["y"]), (47, 227, 207)) for n in lab["nodes"].values()]
    for p, c in marks:
        for d in range(-5, 6):
            for e in range(-5, 6):
                if d * d + e * e <= 25:
                    px(int(p[0] / pc * scale) + d, int(p[1] / pc * scale) + e, c)
    raw = b"".join(b"\x00" + bytes(v for p in row for v in p) for row in img)

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    with open(path, "wb") as fh:
        fh.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", W, H, 8, 2, 0, 0, 0))
                 + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def _xy(s: str) -> Tuple[float, float]:
    x, y = s.split(",")
    return float(x), float(y)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Build a RavenScope lab model from a USD room scan")
    p.add_argument("usda", help="scan in USDA (text) form")
    p.add_argument("-o", "--out", default="lab.scan.json")
    p.add_argument("--name", default="Lab (from scan)")
    p.add_argument("--hub", type=_xy, help="router position X,Y in scan coordinates (m)")
    p.add_argument("--node", action="append", default=[], metavar="NAME=X,Y",
                   help="board position in scan coordinates; repeat per board")
    p.add_argument("--wall", action="append", default=[], metavar="X0,Y0,X1,Y1",
                   help="extra wall segment in scan coordinates; repeatable")
    p.add_argument("--png", default=None, help="also write a preview image")
    p.add_argument("--layout-only", action="store_true",
                   help="write the floor plan, walls and zones without router/board positions "
                        "(add them later); /map then shows the layout only")
    a = p.parse_args(argv)
    nodes = {}
    for spec in a.node:
        k, _, v = spec.partition("=")
        nodes[k.strip()] = _xy(v)
    walls = []
    for spec in a.wall:
        v = [float(t) for t in spec.split(",")]
        walls.append(((v[0], v[1]), (v[2], v[3])))
    with open(a.usda, "r", encoding="utf-8") as fh:
        text = fh.read()
    try:
        lab, info = convert(text, name=a.name, hub=a.hub, nodes=nodes, walls_extra=walls,
                            source=os.path.basename(a.usda), allow_layout_only=a.layout_only)
    except ValueError as e:
        print(f"usd_to_lab: {e}", file=sys.stderr)
        return 2
    with open(a.out, "w", encoding="utf-8") as fh:
        json.dump(lab, fh, indent=1)
    print(f"{a.out}: room {lab['room']['width']} x {lab['room']['height']} m, rotated "
          f"{info['angle_deg']:.2f} deg, {len(lab['zones'])} zones, {len(lab['walls'])} walls, "
          f"{len(lab['nodes'])} nodes ({info['cells']} occupied 0.1 m cells)")
    if a.png:
        write_png(lab, a.png)
        print(f"preview: {a.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
