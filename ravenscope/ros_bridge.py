"""ROS 2 bridge: publishes a running RavenScope's sensing as ROS 2 topics.

A thin client of RavenScope's HTTP API (like mcp_server.py): it reads the lab
model once from /api/lab, follows /api/stream (Server-Sent Events) and turns
each snapshot into standard ROS 2 messages. RavenScope itself stays stdlib-only;
only this process needs rclpy, which comes from a ROS 2 install, not pip:

    source /opt/ros/lyrical/setup.bash
    python3 -m ravenscope.ros_bridge --url http://127.0.0.1:8731     # or ros/run_bridge.sh

Topics (namespace /lab_motion by default; standard message types only):

    state            std_msgs/String     EMPTY / STILL / MOTION / ACTIVE / NO DATA (latched)
    motion_energy    std_msgs/Float32    fused motion energy 0..1
    occupied         std_msgs/Bool       moving, or a still person seen by the CSI tier (latched)
    zone             std_msgs/String     hottest zone, "" when none (latched)
    presence         std_msgs/String     CSI tier: empty / still / still (breathing) / moving (latched)
    posture          std_msgs/String     trained posture class, "" when none (latched)
    breathing_rate   std_msgs/Float32    breaths per minute, NaN when not read
    snapshot         std_msgs/String     the full snapshot as JSON
    activity_grid    nav_msgs/OccupancyGrid   motion heat as cost 0..100, in the map frame,
                                         for a Nav2 StaticLayer (ros/nav2_activity_layer.yaml)
    activity_grid_updates  map_msgs/OccupancyGridUpdate  each new grid as an update, the
                                         incremental path Nav2's StaticLayer listens to with
                                         subscribe_to_updates (and RViz's Map display too)
    lab_map          nav_msgs/OccupancyGrid   scanned floor plan + walls (latched)
    markers          visualization_msgs/MarkerArray   walls, zones, router, boards, links
    /diagnostics     diagnostic_msgs/DiagnosticArray  room, zones, links, calibration
    tf_static        map -> lab_motion

Frames. Lab files use y downwards (as /map draws them); ROS uses y upwards.
`lab_motion` is the lab's own frame with y up and its origin at the lab's
bottom-left corner. With `--align auto` and a lab file made by
tools/usd_to_lab.py (it stores a "frame" block), the map frame is the scan's
coordinate frame, so the grids line up with the scanning robot's own map. Use
`--align X,Y,YAW` (metres, degrees) to place any other lab file in the map.

It never identifies or counts people: it reports where motion is.
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Optional, Sequence, Tuple

Pose = Tuple[float, float, float]          # tx, ty, yaw (rad): lab_motion frame in the map frame

MOVING_STATES = ("MOTION", "ACTIVE")


# ---------------------------------------------------------------------------
# frames
# ---------------------------------------------------------------------------
def lab_pose(lab: Dict[str, Any], align: str = "auto") -> Pose:
    """Pose of the lab_motion frame (lab, y up, origin bottom-left) in the map frame.

    auto + a usd_to_lab "frame" block: room = rotate(scan, r) - offset with y
    flipped, so scan = rotate(local + offset, -r): yaw = -r, t = rotate(offset, -r).
    auto without one: identity. "X,Y,YAW": explicit, YAW in degrees.
    """
    if align and align != "auto":
        x, y, yaw = (float(v) for v in align.split(","))
        return (x, y, math.radians(yaw))
    fr = lab.get("frame")
    if not fr:
        return (0.0, 0.0, 0.0)
    yaw = -math.radians(float(fr.get("rotation_deg", 0.0)))
    ox, oy = (float(v) for v in fr["offset"])
    c, s = math.cos(yaw), math.sin(yaw)
    return (ox * c - oy * s, ox * s + oy * c, yaw)


def lab_to_map(x: float, y: float, height: float, pose: Pose) -> Tuple[float, float]:
    """Lab-file point (y down) -> map frame."""
    lx, ly = x, height - y
    tx, ty, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (lx * c - ly * s + tx, lx * s + ly * c + ty)


def map_to_lab(mx: float, my: float, height: float, pose: Pose) -> Tuple[float, float]:
    """Map-frame point -> lab-file point (y down)."""
    tx, ty, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = mx - tx, my - ty
    lx, ly = dx * c + dy * s, -dx * s + dy * c
    return (lx, height - ly)


def quaternion_z(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


# ---------------------------------------------------------------------------
# grids (rasterised in the map frame, so Nav2 needs no transform)
# ---------------------------------------------------------------------------
class Raster:
    """An axis-aligned map-frame grid covering the lab rectangle."""

    def __init__(self, lab: Dict[str, Any], pose: Pose, res: float, margin: float = 0.0):
        w, h = float(lab["room"]["width"]), float(lab["room"]["height"])
        corners = [lab_to_map(x, y, h, pose) for x, y in ((0, 0), (w, 0), (w, h), (0, h))]
        xs, ys = [c[0] for c in corners], [c[1] for c in corners]
        self.res = res
        self.ox = math.floor((min(xs) - margin) / res) * res
        self.oy = math.floor((min(ys) - margin) / res) * res
        self.width = int(math.ceil((max(xs) + margin - self.ox) / res))
        self.height = int(math.ceil((max(ys) + margin - self.oy) / res))
        self.lab_w, self.lab_h, self.pose = w, h, pose

    def cells(self):
        """(index, lab x, lab y) for every cell centre, rows from the origin up."""
        for r in range(self.height):
            my = self.oy + (r + 0.5) * self.res
            for c in range(self.width):
                mx = self.ox + (c + 0.5) * self.res
                x, y = map_to_lab(mx, my, self.lab_h, self.pose)
                yield r * self.width + c, x, y

    def inside(self, x: float, y: float) -> bool:
        return 0.0 <= x < self.lab_w and 0.0 <= y < self.lab_h


def heat_lookup(raster: Raster, grid: Sequence[int]) -> List[int]:
    """For each raster cell, the index into RavenScope's heat list (-1 outside).
    The mapper's cells are width/nx x height/ny, row j counted from the top."""
    nx, ny = int(grid[0]), int(grid[1])
    cw, ch = raster.lab_w / nx, raster.lab_h / ny
    out = [-1] * (raster.width * raster.height)
    for k, x, y in raster.cells():
        if raster.inside(x, y):
            out[k] = min(ny - 1, int(y / ch)) * nx + min(nx - 1, int(x / cw))
    return out


def heat_to_cost(v: float, threshold: float, cost_max: int) -> int:
    """0 below the threshold, rising linearly to cost_max at heat 1."""
    if v < threshold:
        return 0
    return max(1, min(cost_max, int(round(cost_max * (v - threshold) / max(1e-6, 1.0 - threshold)))))


def activity_cells(heat: Sequence[float], lookup: Sequence[int], threshold: float,
                   cost_max: int) -> List[int]:
    """OccupancyGrid data (0..100) from held heat. Cells outside the lab are 0
    (free), not unknown: with use_maximum in the layer they then change nothing."""
    costs = [heat_to_cost(h, threshold, cost_max) for h in heat]
    return [costs[i] if 0 <= i < len(costs) else 0 for i in lookup]


def floorplan_cells(lab: Dict[str, Any], raster: Raster) -> List[int]:
    """OccupancyGrid data of the lab itself: tall and furniture-height scan cells
    and walls 100, open floor 0, outside the lab -1 (unknown)."""
    fp = lab.get("floorplan") or {}
    rows, pc = fp.get("rows") or [], float(fp.get("cell") or 0)
    out = [-1] * (raster.width * raster.height)
    for k, x, y in raster.cells():
        if not raster.inside(x, y):
            continue
        val = 0
        if rows and pc > 0:
            r, c = int(y / pc), int(x / pc)
            if 0 <= r < len(rows) and 0 <= c < len(rows[r]) and rows[r][c] in "Wf":
                val = 100
        out[k] = val
    for w in lab.get("walls") or []:
        a = lab_to_map(w["x0"], w["y0"], raster.lab_h, raster.pose)
        b = lab_to_map(w["x1"], w["y1"], raster.lab_h, raster.pose)
        n = int(math.hypot(b[0] - a[0], b[1] - a[1]) / (raster.res / 2)) + 1
        for i in range(n + 1):
            mx = a[0] + (b[0] - a[0]) * i / n
            my = a[1] + (b[1] - a[1]) * i / n
            c, r = int((mx - raster.ox) / raster.res), int((my - raster.oy) / raster.res)
            if 0 <= r < raster.height and 0 <= c < raster.width:
                out[r * raster.width + c] = 100
    return out


class HeatHold:
    """Per-cell hold-and-decay so costs do not flicker: held = max(new, held*e^(-dt/hold))."""

    def __init__(self, hold_s: float = 5.0):
        self.hold_s = hold_s
        self.values: List[float] = []
        self.t: Optional[float] = None

    def update(self, heat: Sequence[float], now: float) -> List[float]:
        if len(self.values) != len(heat):
            self.values = [0.0] * len(heat)
        k = 0.0 if self.t is None or self.hold_s <= 0 else math.exp(-(now - self.t) / self.hold_s)
        self.t = now
        self.values = [max(float(h), v * k) for h, v in zip(heat, self.values)]
        return self.values


def gated_heat(s: Dict[str, Any]) -> List[float]:
    """Heat counts only once calibrated and while the room reads as moving
    (the same rule RavenScope uses to name a zone)."""
    heat = s.get("heat") or []
    if s.get("calibrating") or s.get("state") not in MOVING_STATES:
        return [0.0] * len(heat)
    return [float(h) for h in heat]


# ---------------------------------------------------------------------------
# scalars, diagnostics, markers
# ---------------------------------------------------------------------------
def scalar_fields(s: Dict[str, Any]) -> Dict[str, Any]:
    csi = s.get("csi") or {}
    breath = csi.get("breathing") or {}
    posture = csi.get("posture") or {}
    presence = (csi.get("presence") or "") if csi.get("live") else ""
    return {
        "state": str(s.get("state", "")),
        "motion_energy": float(s.get("energy") or 0.0),
        "occupied": s.get("state") in MOVING_STATES or presence.startswith("still"),
        "zone": str(s.get("zone") or ""),
        "presence": presence,
        "posture": str(posture.get("label") or "") if posture.get("status") == "ok" else "",
        "breathing_rate": float(breath["bpm"]) if breath.get("status") == "ok" and breath.get("bpm") else math.nan,
    }


OK, WARN, ERROR = 0, 1, 2


def diagnostics(s: Dict[str, Any]) -> List[Dict[str, Any]]:
    """DiagnosticStatus-shaped dicts: name, level, message, values."""
    out = []
    state = s.get("state", "")
    out.append({"name": "lab_motion: room", "level": ERROR if state == "NO DATA" else OK,
                "message": "calibrating" if s.get("calibrating") else state,
                "values": {"state": state, "energy": f"{s.get('energy', 0):.3f}",
                           "links": str(s.get("n_links", 0)), "reliable_links": str(s.get("n_reliable", 0)),
                           "zone": s.get("zone") or ""}})
    zones = s.get("zones") or []
    if zones:
        out.append({"name": "lab_motion: zones", "level": OK, "message": s.get("zone") or "no zone",
                    "values": {z["name"]: f"{z['score']:.3f}" for z in zones}})
    for l in s.get("links") or []:
        out.append({"name": f"lab_motion: link {l['bssid']}",
                    "level": WARN if l.get("stale") or not l.get("reliable") else OK,
                    "message": "stale" if l.get("stale") else ("ok" if l.get("reliable") else "unreliable"),
                    "values": {"rssi_dbm": str(l.get("rssi")), "energy": f"{l.get('energy', 0):.3f}",
                               "noise_floor": f"{l.get('floor', 0):.3f}"}})
    csi = s.get("csi") or {}
    if csi.get("live"):
        dist = float(csi.get("cal_disturbed") or 0.0)
        out.append({"name": "lab_motion: csi", "level": WARN if dist > 0.25 else OK,
                    "message": f"calibration disturbed {dist:.0%}" if dist > 0.25 else csi.get("presence", ""),
                    "values": {"frames_per_s": str(csi.get("rate")), "cal_disturbed": f"{dist:.2f}",
                               **{f"{l['link']} frames_per_s": str(l.get("rate")) for l in csi.get("links", [])}}})
    return out


def marker_specs(lab: Dict[str, Any], pose: Pose, energies: Optional[Dict[str, float]] = None
                 ) -> List[Dict[str, Any]]:
    """Marker descriptions in the map frame (kind, ns, points, colour, ...)."""
    h = float(lab["room"]["height"])
    P = lambda x, y: lab_to_map(x, y, h, pose)
    specs = []
    walls = []
    for w in lab.get("walls") or []:
        walls += [P(w["x0"], w["y0"]), P(w["x1"], w["y1"])]
    if walls:
        specs.append({"kind": "lines", "ns": "walls", "points": walls, "rgba": (1.0, 0.76, 0.29, 1.0), "scale": 0.08})
    zl = []
    for z in lab.get("zones") or []:
        c = [P(z["x0"], z["y0"]), P(z["x1"], z["y0"]), P(z["x1"], z["y1"]), P(z["x0"], z["y1"])]
        for i in range(4):
            zl += [c[i], c[(i + 1) % 4]]
        cx, cy = P((z["x0"] + z["x1"]) / 2, (z["y0"] + z["y1"]) / 2)
        specs.append({"kind": "text", "ns": "zone_names", "points": [(cx, cy)], "text": z["name"],
                      "rgba": (0.9, 0.95, 1.0, 0.9), "scale": 0.35})
    if zl:
        specs.append({"kind": "lines", "ns": "zones", "points": zl, "rgba": (0.18, 0.89, 0.81, 0.6), "scale": 0.03})
    hub = lab.get("hub")
    if hub:
        hp = P(hub["x"], hub["y"])
        specs.append({"kind": "sphere", "ns": "hub", "points": [hp], "rgba": (0.54, 0.49, 1.0, 1.0), "scale": 0.3})
        for name, n in (lab.get("nodes") or {}).items():
            np_ = P(n["x"], n["y"])
            specs.append({"kind": "sphere", "ns": "nodes", "points": [np_], "rgba": (0.18, 0.89, 0.81, 1.0),
                          "scale": 0.22, "text": name})
            e = max(0.0, min(1.0, (energies or {}).get(f"{name}>hub", 0.0)))
            specs.append({"kind": "lines", "ns": "links", "points": [np_, hp],
                          "rgba": (0.18, 0.89, 0.81, 0.25 + 0.75 * e), "scale": 0.03 + 0.12 * e,
                          "text": f"{name}>hub"})
    return specs


# ---------------------------------------------------------------------------
# RavenScope HTTP
# ---------------------------------------------------------------------------
def fetch_lab(base: str) -> Optional[Dict[str, Any]]:
    try:
        with urllib.request.urlopen(base.rstrip("/") + "/api/lab", timeout=5) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        if e.code == 404:
            return None                      # RavenScope runs without --lab
        raise


def iter_sse(base: str, timeout: float = 20.0):
    """Yield state snapshots from /api/stream until the connection drops."""
    with urllib.request.urlopen(base.rstrip("/") + "/api/stream", timeout=timeout) as r:
        event, data = "", []
        for raw in r:
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            if not line:
                if event == "state" and data:
                    try:
                        yield json.loads("\n".join(data))
                    except ValueError:
                        pass
                event, data = "", []
            elif line.startswith("event:"):
                event = line[6:].strip()
            elif line.startswith("data:"):
                data.append(line[5:].strip())


# ---------------------------------------------------------------------------
# the node (needs rclpy)
# ---------------------------------------------------------------------------
def build_node(args):
    import rclpy  # noqa: F401  (from a ROS 2 install, not pip)
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import Bool, Float32, String
    from nav_msgs.msg import OccupancyGrid
    from map_msgs.msg import OccupancyGridUpdate
    from geometry_msgs.msg import Point, TransformStamped
    from visualization_msgs.msg import Marker, MarkerArray
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class LabMotionBridge(Node):
        def __init__(self):
            super().__init__("lab_motion_bridge")
            ns = "/" + args.ns.strip("/")
            self.pub = {
                "state": self.create_publisher(String, f"{ns}/state", latched),
                "motion_energy": self.create_publisher(Float32, f"{ns}/motion_energy", qos_profile_sensor_data),
                "occupied": self.create_publisher(Bool, f"{ns}/occupied", latched),
                "zone": self.create_publisher(String, f"{ns}/zone", latched),
                "presence": self.create_publisher(String, f"{ns}/presence", latched),
                "posture": self.create_publisher(String, f"{ns}/posture", latched),
                "breathing_rate": self.create_publisher(Float32, f"{ns}/breathing_rate", qos_profile_sensor_data),
                "snapshot": self.create_publisher(String, f"{ns}/snapshot", qos_profile_sensor_data),
            }
            self.grid_pub = self.create_publisher(OccupancyGrid, f"{ns}/activity_grid", latched)
            self.update_pub = self.create_publisher(OccupancyGridUpdate, f"{ns}/activity_grid_updates", 10)
            self.map_pub = self.create_publisher(OccupancyGrid, f"{ns}/lab_map", latched)
            self.marker_pub = self.create_publisher(MarkerArray, f"{ns}/markers", latched)
            self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
            self.tf = StaticTransformBroadcaster(self)
            self._lock = threading.Lock()
            self._snap: Optional[dict] = None
            self._new = False
            self._lab_dirty = False
            self.lab: Optional[dict] = None
            self.pose: Pose = (0.0, 0.0, 0.0)
            self.raster: Optional[Raster] = None
            self.lookup: List[int] = []
            self.lookup_grid: Optional[Tuple[int, int]] = None
            self._grid_sent = False
            self.hold = HeatHold(args.hold)
            self._last_scalars: Dict[str, Any] = {}
            threading.Thread(target=self._reader, daemon=True).start()
            self.create_timer(0.1, self._on_tick)
            self.create_timer(1.0 / max(0.1, args.grid_rate), self._on_grid)
            self.get_logger().info(f"following {args.url}, publishing under {ns}, map frame '{args.frame}'")

        # -- HTTP side (own thread) ------------------------------------------
        def _reader(self):
            while rclpy.ok():
                try:
                    lab = fetch_lab(args.url)
                    with self._lock:
                        self.lab, self._lab_dirty = lab, True
                    for snap in iter_sse(args.url):
                        with self._lock:
                            self._snap, self._new = snap, True
                except Exception as e:                     # RavenScope down or restarting
                    self.get_logger().warn(f"RavenScope at {args.url} unavailable ({e}); retrying",
                                           throttle_duration_sec=30.0)
                time.sleep(2.0)

        # -- ROS side ----------------------------------------------------------
        def _on_tick(self):
            with self._lock:
                snap, new, lab_dirty = self._snap, self._new, self._lab_dirty
                self._new = self._lab_dirty = False
            if lab_dirty:
                self._setup_lab()
            if not new or snap is None:
                return
            f = scalar_fields(snap)
            for key in ("motion_energy", "breathing_rate"):
                self.pub[key].publish(Float32(data=float(f[key])))
            for key in ("state", "zone", "presence", "posture"):
                if self._last_scalars.get(key) != f[key]:          # latched: publish on change
                    self.pub[key].publish(String(data=f[key]))
            if self._last_scalars.get("occupied") != f["occupied"]:
                self.pub["occupied"].publish(Bool(data=bool(f["occupied"])))
            self._last_scalars = f
            self.pub["snapshot"].publish(String(data=json.dumps(snap, separators=(",", ":"))))
            arr = DiagnosticArray()
            arr.header.stamp = self.get_clock().now().to_msg()
            for d in diagnostics(snap):
                arr.status.append(DiagnosticStatus(
                    level=bytes([d["level"]]), name=d["name"], message=str(d["message"]),
                    hardware_id="ravenscope",
                    values=[KeyValue(key=k, value=str(v)) for k, v in d["values"].items()]))
            self.diag_pub.publish(arr)

        def _setup_lab(self):
            lab = self.lab
            if lab is None:
                self.raster = None
                self.get_logger().info("RavenScope has no lab model: publishing topics without grids")
                return
            self.pose = lab_pose(lab, args.align)
            self.raster = Raster(lab, self.pose, args.grid_res)
            self.lookup, self.lookup_grid = [], None
            self._grid_sent = False
            tx, ty, yaw = self.pose
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = args.frame, args.lab_frame
            t.transform.translation.x, t.transform.translation.y = tx, ty
            q = quaternion_z(yaw)
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf.sendTransform(t)
            fp_res = float((lab.get("floorplan") or {}).get("cell") or args.grid_res)
            map_raster = Raster(lab, self.pose, fp_res)
            self.map_pub.publish(self._grid_msg(map_raster, floorplan_cells(lab, map_raster)))
            self._publish_markers({})
            self.get_logger().info(
                f"lab '{lab.get('name')}': {lab['room']['width']} x {lab['room']['height']} m, "
                f"pose in '{args.frame}' = ({tx:.2f}, {ty:.2f}, {math.degrees(yaw):.2f} deg), "
                f"{len(lab.get('nodes') or {})} boards" + (", layout only" if lab.get("layout_only") else ""))

        def _grid_msg(self, raster: Raster, data: List[int]):
            m = OccupancyGrid()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = args.frame
            m.info.map_load_time = m.header.stamp
            m.info.resolution = float(raster.res)
            m.info.width, m.info.height = raster.width, raster.height
            m.info.origin.position.x, m.info.origin.position.y = raster.ox, raster.oy
            m.info.origin.orientation.w = 1.0
            m.data = data
            return m

        def _on_grid(self):
            with self._lock:
                snap = self._snap
            if self.raster is None or snap is None or not snap.get("grid"):
                return
            grid = tuple(snap["grid"])
            if grid != self.lookup_grid:
                self.lookup, self.lookup_grid = heat_lookup(self.raster, grid), grid
                self._grid_sent = False
            held = self.hold.update(gated_heat(snap), time.monotonic())
            data = activity_cells(held, self.lookup, args.threshold, args.cost_max)
            # The full grid goes out once per lab and grid geometry (latched, for
            # late joiners); every change after that is an OccupancyGridUpdate on
            # <topic>_updates, which Nav2's StaticLayer (subscribe_to_updates) and
            # RViz apply in place instead of reloading a whole map each second.
            if not self._grid_sent:
                self.grid_pub.publish(self._grid_msg(self.raster, data))
                self._grid_sent = True
            u = OccupancyGridUpdate()                      # what Nav2's StaticLayer listens to
            u.header.stamp = self.get_clock().now().to_msg()
            u.header.frame_id = args.frame
            u.x, u.y, u.width, u.height = 0, 0, self.raster.width, self.raster.height
            u.data = data
            self.update_pub.publish(u)
            self._publish_markers({l["bssid"]: l["energy"] for l in snap.get("links") or []})

        def _publish_markers(self, energies):
            arr, stamp = MarkerArray(), self.get_clock().now().to_msg()
            for i, sp in enumerate(marker_specs(self.lab, self.pose, energies)):
                m = Marker()
                m.header.frame_id, m.header.stamp = args.frame, stamp
                m.ns, m.id, m.action = sp["ns"], i, Marker.ADD
                m.pose.orientation.w = 1.0
                m.color.r, m.color.g, m.color.b, m.color.a = sp["rgba"]
                if sp["kind"] == "lines":
                    m.type = Marker.LINE_LIST
                    m.scale.x = sp["scale"]
                    m.points = [Point(x=x, y=y, z=0.05) for x, y in sp["points"]]
                elif sp["kind"] == "sphere":
                    m.type = Marker.SPHERE
                    m.scale.x = m.scale.y = m.scale.z = sp["scale"]
                    m.pose.position.x, m.pose.position.y = sp["points"][0]
                    m.pose.position.z = 0.3
                else:
                    m.type = Marker.TEXT_VIEW_FACING
                    m.text = sp["text"]
                    m.scale.z = sp["scale"]
                    m.pose.position.x, m.pose.position.y = sp["points"][0]
                    m.pose.position.z = 0.5
                arr.markers.append(m)
            self.marker_pub.publish(arr)

    return LabMotionBridge()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Publish RavenScope's sensing as ROS 2 topics")
    p.add_argument("--url", default="http://127.0.0.1:8731", help="RavenScope base URL")
    p.add_argument("--ns", default="lab_motion", help="topic namespace (default lab_motion)")
    p.add_argument("--frame", default="map", help="frame of the grids and markers (Nav2's global frame)")
    p.add_argument("--lab-frame", default="lab_motion", help="name of the lab's own TF frame")
    p.add_argument("--align", default="auto",
                   help="'auto' (scan frame from a usd_to_lab file, else identity) or X,Y,YAW "
                        "(metres, degrees): where the lab's bottom-left corner sits in the map")
    p.add_argument("--grid-res", type=float, default=0.25, help="activity grid resolution, m")
    p.add_argument("--threshold", type=float, default=0.15, help="heat below this costs nothing")
    p.add_argument("--cost-max", type=int, default=100, help="cost at heat 1 (0..100)")
    p.add_argument("--hold", type=float, default=5.0, help="seconds a cost takes to decay to 37 %%")
    p.add_argument("--grid-rate", type=float, default=1.0, help="activity grid publish rate, Hz")
    a, ros_args = p.parse_known_args(argv)
    if not 0 <= a.cost_max <= 100:
        p.error("--cost-max must be 0..100")
    try:
        import rclpy
    except ImportError:
        print("raven-scope-ros needs rclpy from a ROS 2 install: source /opt/ros/<distro>/setup.bash "
              "and run it with that Python (see ros/run_bridge.sh)")
        return 2
    rclpy.init(args=ros_args or None)
    node = build_node(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
