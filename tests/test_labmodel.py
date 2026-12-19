"""Tests for the lab model, zone mapper and lab simulator."""
import os
import unittest

from ravenscope.capture.labsim import LabSimBackend
from ravenscope.engine import SensingEngine
from ravenscope.labmodel import LabModel, ZoneMapper, excess_path

EXAMPLE = os.path.join(os.path.dirname(__file__), "..", "lab.example.json")


def model():
    return LabModel.load(EXAMPLE)


class LabModelTest(unittest.TestCase):
    def test_load_example(self):
        m = model()
        self.assertEqual(len(m.nodes), 6)
        self.assertEqual([z.name for z in m.zones][0], "Bench A")
        self.assertEqual(LabModel.from_dict(m.to_dict()).to_dict(), m.to_dict())

    def test_rejects_node_outside_room(self):
        d = model().to_dict()
        d["nodes"]["w9"] = {"x": 20, "y": 1}
        with self.assertRaises(ValueError):
            LabModel.from_dict(d)

    def test_link_ends(self):
        m = model()
        self.assertEqual(m.link_ends("w1>hub"), ((0.3, 0.3), (5.0, 3.5)))
        self.assertIsNotNone(m.link_ends("w1>w3"))
        self.assertIsNone(m.link_ends("w9>hub"))
        self.assertIsNone(m.link_ends("02:00:00:00:00:01"))

    def test_excess_path(self):
        self.assertAlmostEqual(excess_path(1, 0, (0, 0), (2, 0)), 0.0)
        self.assertAlmostEqual(excess_path(1, 1, (0, 0), (2, 0)), 2 * 2 ** 0.5 - 2)


class ZoneMapperTest(unittest.TestCase):
    def setUp(self):
        self.mapper = ZoneMapper(model())

    def test_quiet_room_names_no_zone(self):
        r = self.mapper.locate({f"w{i}>hub": 0.02 for i in range(1, 7)})
        self.assertEqual(r["zone"], "")
        self.assertEqual(len(r["heat"]), r["grid"][0] * r["grid"][1])

    def test_single_link_picks_its_zone(self):
        # each corner node's link to the central hub crosses one zone
        expect = {"w1": "Bench A", "w3": "Bench B", "w4": "Robot cell", "w6": "Desks"}
        for node, zone in expect.items():
            energies = {f"w{i}>hub": 0.0 for i in range(1, 7)}
            energies[f"{node}>hub"] = 1.0
            self.assertEqual(self.mapper.locate(energies)["zone"], zone, node)

    def test_unknown_links_ignored(self):
        r = self.mapper.locate({"aa:bb": 5.0})
        self.assertEqual(r["zone"], "")
        self.assertIsNone(r["peak"])


class LabSimTest(unittest.TestCase):
    def test_walker_tour(self):
        b = LabSimBackend(model(), seed=1, t0=0.0)
        self.assertIsNone(b.walker(5.0)[0])                 # empty at the start
        pos, _ = b.walker(b.empty_s + 1.0)
        self.assertIsNotNone(pos)
        s = b.read()
        self.assertEqual(sorted(s.links), [f"w{i}>hub" for i in range(1, 7)])
        self.assertTrue(all(v == int(v) for v in s.links.values()))   # 1 dB steps

    def test_engine_finds_walker_zone(self):
        """Run the full pipeline on simulated time; the named zone should
        match the zone the walker stands in more often than not."""
        m = model()
        sim = LabSimBackend(m, seed=3, t0=0.0, empty_s=30.0)
        eng = SensingEngine(sim, interval=0.2, calibrate_seconds=30.0,
                            mapper=ZoneMapper(m))
        dt, t = 0.2, 0.0
        calibrated = False
        hits = named = 0
        while t < sim.period:
            sample = _read_at(sim, t)
            calibrating = t < 30.0
            eng._process(sample, calibrating)
            if not calibrating and not calibrated:
                for p in eng.procs.values():
                    p.finalize_calibration()
                calibrated = True
            pos, v = sim.walker(t)
            snap = eng.snapshot
            if pos and v > 0 and snap.zone:
                truth = [z.name for z in m.zones if z.contains(*pos)]
                if truth:
                    named += 1
                    hits += snap.zone in truth
            t += dt
        self.assertGreater(named, 20)
        self.assertGreater(hits / named, 0.5, f"{hits}/{named}")


def _read_at(sim, t):
    import ravenscope.capture.labsim as ls
    real = ls.time.time
    ls.time.time = lambda: t
    try:
        return sim.read()
    finally:
        ls.time.time = real


if __name__ == "__main__":
    unittest.main()


class LabPyFormat(unittest.TestCase):
    """The labmodel loader also reads ravenscope/lab.py's format (examples/lab.json)."""

    def test_example_and_options(self):
        import json as _json
        import os as _os
        from ravenscope.labmodel import LabModel, ZoneMapper
        path = _os.path.join(_os.path.dirname(_os.path.dirname(__file__)), "examples", "lab.json")
        m = LabModel.load(path)
        self.assertEqual(m.hub, (4.0, 3.0))
        self.assertEqual((len(m.nodes), len(m.zones)), (8, 12))
        self.assertEqual(m.doors, [(0.0, 5.0)])
        zm = ZoneMapper(m)
        self.assertEqual(zm.width, 1.0)                       # from fresnel_width
        self.assertEqual(zm.locate({"w7>hub": 1.0})["zone"], "B1")
        d = _json.load(open(path))
        d["zones"] = {"size": 2.0, "blocked": ["B2"]}
        d["noisy_zones"] = {"B1": 1.0}
        m2 = LabModel.from_dict(d)
        self.assertNotIn("B2", [z.name for z in m2.zones])
        scores = {z["name"]: z["score"] for z in ZoneMapper(m2).locate({"w7>hub": 1.0})["zones"]}
        self.assertEqual(scores["B1"], 0.0)                   # discounted as noisy
        self.assertEqual(LabModel.from_dict(m2.to_dict()).noisy_zones, {"B1": 1.0})
