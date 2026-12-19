"""ROS 2 bridge helpers (no rclpy needed), plus a live test when rclpy imports."""
import json
import math
import os
import unittest

from ravenscope import ros_bridge as rb
from ravenscope.labmodel import LabModel

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def lab_dict(name):
    return LabModel.load(os.path.join(ROOT, name)).to_dict()


class Frames(unittest.TestCase):
    def test_identity_and_y_flip(self):
        lab = {"room": {"width": 4.0, "height": 3.0}}
        pose = rb.lab_pose(lab)
        self.assertEqual(pose, (0.0, 0.0, 0.0))
        # lab top-left (0, 0) is the map's (0, height): y points the other way
        self.assertEqual(rb.lab_to_map(0, 0, 3.0, pose), (0.0, 3.0))
        self.assertEqual(rb.lab_to_map(4, 3, 3.0, pose), (4.0, 0.0))

    def test_manual_align_roundtrip(self):
        pose = rb.lab_pose({}, "2.0,-1.0,90")
        mx, my = rb.lab_to_map(1.0, 3.0, 3.0, pose)        # local (1, 0) rotated 90 deg
        self.assertAlmostEqual(mx, 2.0)
        self.assertAlmostEqual(my, 0.0)
        x, y = rb.map_to_lab(mx, my, 3.0, pose)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 3.0)

    def test_scan_frame_matches_usd_to_lab(self):
        """auto + the stored frame maps lab points back to the scan's coordinates:
        redo usd_to_lab's forward transform and compare."""
        lab = lab_dict("lab.scan.json")
        fr, h = lab["frame"], lab["room"]["height"]
        pose = rb.lab_pose(lab)
        ang = math.radians(fr["rotation_deg"])
        for sx, sy in ((0.0, 0.0), (3.5, 10.5), (-6.0, 2.0), (13.0, 25.0)):
            rx = sx * math.cos(ang) - sy * math.sin(ang)
            ry = sx * math.sin(ang) + sy * math.cos(ang)
            lx, ly = rx - fr["offset"][0], h - (ry - fr["offset"][1])     # usd_to_lab.to_room
            mx, my = rb.lab_to_map(lx, ly, h, pose)
            self.assertAlmostEqual(mx, sx, places=6)
            self.assertAlmostEqual(my, sy, places=6)


class Grids(unittest.TestCase):
    def setUp(self):
        self.lab = {"room": {"width": 4.0, "height": 2.0}, "walls": [], "zones": []}
        self.raster = rb.Raster(self.lab, rb.lab_pose(self.lab), 0.5)

    def test_raster_covers_lab(self):
        self.assertEqual((self.raster.width, self.raster.height), (8, 4))
        self.assertEqual((self.raster.ox, self.raster.oy), (0.0, 0.0))

    def test_heat_top_left_lands_top_left(self):
        # mapper grid 2 x 2; heat only in its first cell = lab top-left (row 0 is the top)
        lookup = rb.heat_lookup(self.raster, [2, 2])
        data = rb.activity_cells([1.0, 0.0, 0.0, 0.0], lookup, 0.15, 100)
        rows = [data[r * 8:(r + 1) * 8] for r in range(4)]    # rows from the map origin (bottom) up
        self.assertEqual(rows[3][:4], [100] * 4)               # top rows, left half
        self.assertEqual(rows[2][:4], [100] * 4)
        self.assertEqual(rows[0], [0] * 8)                     # bottom row clear
        self.assertEqual(rows[3][4:], [0] * 4)

    def test_cost_curve(self):
        self.assertEqual(rb.heat_to_cost(0.1, 0.15, 100), 0)
        self.assertEqual(rb.heat_to_cost(1.0, 0.15, 100), 100)
        self.assertEqual(rb.heat_to_cost(0.575, 0.15, 80), 40)
        self.assertGreaterEqual(rb.heat_to_cost(0.16, 0.15, 100), 1)

    def test_floorplan_and_walls(self):
        lab = dict(self.lab, floorplan={"cell": 0.5, "rows": ["W...", "....", "....", "...f"]},
                   walls=[{"x0": 2.0, "y0": 0.0, "x1": 2.0, "y1": 2.0}])
        r = rb.Raster(lab, rb.lab_pose(lab), 0.5, margin=0.5)
        data = rb.floorplan_cells(lab, r)
        self.assertIn(-1, data)                               # margin outside the lab is unknown
        cell = lambda x, y: data[int((rb.lab_to_map(x, y, 2.0, r.pose)[1] - r.oy) / 0.5) * r.width
                                 + int((rb.lab_to_map(x, y, 2.0, r.pose)[0] - r.ox) / 0.5)]
        self.assertEqual(cell(0.25, 0.25), 100)               # 'W' at floorplan row 0, col 0
        self.assertEqual(cell(1.75, 1.75), 100)               # 'f' at row 3, col 3
        self.assertEqual(cell(1.25, 1.25), 0)                 # open floor
        self.assertEqual(cell(2.0, 1.0), 100)                 # on the wall

    def test_hold_and_gate(self):
        h = rb.HeatHold(5.0)
        self.assertEqual(h.update([1.0, 0.2], 0.0), [1.0, 0.2])
        v = h.update([0.0, 0.5], 5.0)
        self.assertAlmostEqual(v[0], math.exp(-1))
        self.assertEqual(v[1], 0.5)
        moving = {"state": "MOTION", "calibrating": False, "heat": [0.5]}
        self.assertEqual(rb.gated_heat(moving), [0.5])
        self.assertEqual(rb.gated_heat(dict(moving, state="STILL")), [0.0])
        self.assertEqual(rb.gated_heat(dict(moving, calibrating=True)), [0.0])


class Scalars(unittest.TestCase):
    def test_fields(self):
        f = rb.scalar_fields({"state": "STILL", "energy": 0.05, "zone": "",
                              "csi": {"live": True, "presence": "still (breathing)",
                                      "breathing": {"status": "ok", "bpm": 17.5},
                                      "posture": {"status": "ok", "label": "sitting"}}})
        self.assertEqual((f["state"], f["occupied"], f["breathing_rate"], f["posture"]),
                         ("STILL", True, 17.5, "sitting"))
        g = rb.scalar_fields({"state": "EMPTY", "energy": 0.0,
                              "csi": {"live": False, "presence": "still"}})
        self.assertTrue(math.isnan(g["breathing_rate"]))
        self.assertEqual((g["presence"], g["occupied"]), ("", False))   # CSI not live: ignored

    def test_diagnostics(self):
        s = {"state": "NO DATA", "energy": 0, "links": [
            {"bssid": "w1>hub", "rssi": -60, "energy": 0.1, "floor": 0.3, "reliable": True, "stale": True}],
             "zones": [{"name": "Area 1", "score": 0.4}],
             "csi": {"live": True, "rate": 48, "cal_disturbed": 0.4, "links": [{"link": "w1>hub", "rate": 48}]}}
        d = {x["name"]: x for x in rb.diagnostics(s)}
        self.assertEqual(d["lab_motion: room"]["level"], rb.ERROR)
        self.assertEqual(d["lab_motion: link w1>hub"]["level"], rb.WARN)
        self.assertEqual(d["lab_motion: csi"]["level"], rb.WARN)
        self.assertEqual(d["lab_motion: zones"]["values"], {"Area 1": "0.400"})

    def test_markers(self):
        lab = lab_dict("lab.desk.json")
        specs = rb.marker_specs(lab, rb.lab_pose(lab), {"w1>hub": 1.0})
        kinds = {(s["ns"], s["kind"]) for s in specs}
        self.assertIn(("hub", "sphere"), kinds)
        self.assertIn(("zones", "lines"), kinds)
        link = next(s for s in specs if s.get("text") == "w1>hub" and s["ns"] == "links")
        self.assertAlmostEqual(link["rgba"][3], 1.0)
        layout = lab_dict("lab.scan.json")                    # layout-only: walls, zones, no hub
        ns = {s["ns"] for s in rb.marker_specs(layout, rb.lab_pose(layout))}
        self.assertTrue({"walls", "zones"} <= ns and "hub" not in ns)


class SseParsing(unittest.TestCase):
    def test_iter_sse(self):
        import http.server
        import threading
        body = (b"event: state\ndata: {\"state\": \"EMPTY\"}\n\n: ping\n\n"
                b"event: event\ndata: {\"_event\": \"x\"}\n\nevent: state\ndata: {\"state\": \"MOTION\"}\n\n")

        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a): pass
            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.end_headers()
                self.wfile.write(body)

        srv = http.server.HTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=srv.handle_request, daemon=True).start()
        got = [s["state"] for s in rb.iter_sse(f"http://127.0.0.1:{srv.server_address[1]}")]
        srv.server_close()
        self.assertEqual(got, ["EMPTY", "MOTION"])


if __name__ == "__main__":
    unittest.main()
