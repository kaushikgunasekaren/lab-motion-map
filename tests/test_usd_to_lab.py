"""tools/usd_to_lab.py on a small synthetic scan."""
import json
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "tools"))
import usd_to_lab  # noqa: E402

from ravenscope.labmodel import LabModel  # noqa: E402


def scan_usda(rotate_deg=0.0, markers=True):
    """A 6 m x 4 m room: walls 2 m tall, one 2 m x 1 m bench 0.9 m tall in the
    middle, written as 0.1 m voxel top faces like the robot-dog exports."""
    r = math.radians(rotate_deg)
    quads = []

    def vox(x, y, z):
        cx, cy = x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)
        quads.extend([(cx - .05, cy - .05, z), (cx + .05, cy - .05, z),
                      (cx + .05, cy + .05, z), (cx - .05, cy + .05, z)])

    for i in range(61):
        for z in (0.5, 1.0, 1.9):
            vox(i * 0.1, 0.0, z)
            vox(i * 0.1, 4.0, z)
    for j in range(41):
        for z in (0.5, 1.0, 1.9):
            vox(0.0, j * 0.1, z)
            vox(6.0, j * 0.1, z)
    for i in range(20):
        for j in range(10):
            vox(2.0 + i * 0.1, 1.5 + j * 0.1, 0.9)
    pts = ", ".join("(%.3f, %.3f, %.3f)" % q for q in quads)
    counts = ", ".join("4" for _ in range(len(quads) // 4))

    def marker(name, x, y):
        cx, cy = x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)
        return f'''  def Sphere "{name}"
  {{
    double3 xformOp:translate = ({cx:.3f}, {cy:.3f}, 0.2)
  }}
'''
    mk = (marker("hub", 3.0, 3.5) + marker("w1", 0.5, 0.5) + marker("w2", 7.0, 2.0)) if markers else ""
    return f'''#usda 1.0
(
  metersPerUnit = 1
  upAxis = "Z"
)
def Xform "Lab"
{{
  def Mesh "obstacles"
  {{
    int[] faceVertexCounts = [{counts}]
    point3f[] points = [{pts}]
  }}
{mk}}}
'''


class UsdToLab(unittest.TestCase):
    def test_room_walls_zone_and_markers(self):
        lab, info = usd_to_lab.convert(scan_usda())
        self.assertAlmostEqual(info["angle_deg"], 0.0, delta=0.5)
        m = LabModel.from_dict(lab)
        self.assertEqual(sorted(m.nodes), ["w1", "w2"])
        x0, y0, x1, y1 = info["outline"]
        self.assertAlmostEqual(x1 - x0, 6.0, delta=0.3)
        self.assertAlmostEqual(abs(y1 - y0), 4.0, delta=0.3)
        self.assertEqual(len(m.walls), 4)
        # w2 sits outside the east wall: its link to the hub goes through it
        self.assertTrue(m.crosses_wall("w2>hub"))
        self.assertFalse(m.crosses_wall("w1>hub"))
        # the bench becomes a zone of about its size
        self.assertGreaterEqual(len(m.zones), 1)
        z = m.zones[0]
        self.assertAlmostEqual(z.x1 - z.x0, 2.0, delta=0.6)
        self.assertAlmostEqual(z.y1 - z.y0, 1.0, delta=0.6)
        rows = lab["floorplan"]["rows"]
        self.assertTrue(any("W" in r for r in rows) and any("f" in r for r in rows))

    def test_rotation_is_straightened(self):
        lab, info = usd_to_lab.convert(scan_usda(rotate_deg=10.0))
        self.assertAlmostEqual(info["angle_deg"], -10.0, delta=0.5)
        x0, y0, x1, y1 = info["outline"]
        self.assertAlmostEqual(x1 - x0, 6.0, delta=0.3)

    def test_needs_positions(self):
        with self.assertRaises(ValueError):
            usd_to_lab.convert(scan_usda(markers=False))
        lab, _ = usd_to_lab.convert(scan_usda(markers=False), hub=(4.0, 2.0),
                                    nodes={"w1": (1.0, 1.0)}, walls_extra=[((3.0, 0.0), (3.0, 4.0))])
        m = LabModel.from_dict(lab)
        self.assertEqual(len(m.walls), 5)
        self.assertTrue(m.crosses_wall("w1>hub"))      # crosses the extra partition

    def test_layout_only(self):
        from ravenscope.capture.labsim import LabSimBackend
        from ravenscope.labmodel import ZoneMapper
        lab, _ = usd_to_lab.convert(scan_usda(markers=False), allow_layout_only=True)
        self.assertTrue(lab["layout_only"])
        self.assertIsNone(lab["hub"])
        m = LabModel.from_dict(lab)
        self.assertEqual((m.hub, m.nodes), (None, {}))
        self.assertEqual(len(m.walls), 4)
        self.assertFalse(m.crosses_wall("w1>hub"))
        self.assertEqual(ZoneMapper(m).locate({"w1>hub": 1.0})["zone"], "")
        self.assertTrue(m.to_dict()["layout_only"])
        with self.assertRaises(RuntimeError):
            LabSimBackend(m)
        bare = {"room": {"width": 5, "height": 5}, "nodes": {}}
        with self.assertRaises(ValueError):
            LabModel.from_dict(bare)                      # not layout-only: needs boards

    def test_cli_writes_loadable_model(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "scan.usda")
            with open(src, "w") as fh:
                fh.write(scan_usda())
            out, png = os.path.join(d, "lab.json"), os.path.join(d, "lab.png")
            self.assertEqual(usd_to_lab.main([src, "-o", out, "--png", png]), 0)
            m = LabModel.load(out)
            self.assertIsNotNone(m.floorplan)
            self.assertIn("floorplan", m.to_dict())
            with open(png, "rb") as fh:
                self.assertEqual(fh.read(8), b"\x89PNG\r\n\x1a\n")


if __name__ == "__main__":
    unittest.main()
