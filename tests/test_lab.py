import json, os, tempfile, unittest
from ravenscope.lab import (lab_from_dict, load_lab, zone_energies, top_zone,
                            grid_zones)

HERE = os.path.dirname(os.path.dirname(__file__))
EXAMPLE = os.path.join(HERE, "examples", "lab.json")


class LabTests(unittest.TestCase):
    def setUp(self):
        self.lab = load_lab(EXAMPLE)

    def test_example_loads_12_zones(self):
        self.assertEqual(len(self.lab.zones), 12)
        self.assertEqual(len(self.lab.nodes), 9)

    def test_motion_on_left_link_lights_left_zones(self):
        e = {f"w{i}>hub": 0.0 for i in range(1, 9)}
        e["w7>hub"] = 1.0          # left-middle node to hub, along y=3
        s = zone_energies(e, self.lab)
        zid, conf = top_zone(s)
        z = self.lab.zone(zid)
        self.assertLess(z.center[0], 4)          # left half
        self.assertAlmostEqual(z.center[1], 3, delta=1.1)
        self.assertGreater(s[zid], s["A4"])      # beats far corner

    def test_quiet_is_empty(self):
        e = {f"w{i}>hub": 0.0 for i in range(1, 9)}
        self.assertEqual(top_zone(zone_energies(e, self.lab)), ("", 0.0))

    def test_unknown_links_ignored(self):
        s = zone_energies({"ghost>hub": 1.0}, self.lab)
        self.assertTrue(all(v == 0.0 for v in s.values()))

    def test_blocked_and_noisy_zones(self):
        d = json.load(open(EXAMPLE))
        d["zones"] = {"size": 2.0, "blocked": ["B2"]}
        d["noisy_zones"] = {"B3": 1.0}
        lab = lab_from_dict(d)
        s = zone_energies({f"w{i}>hub": 1.0 for i in range(1, 9)}, lab)
        self.assertEqual(s["B2"], 0.0)
        self.assertEqual(s["B3"], 0.0)
        self.assertGreater(s["B1"], 0.0)

    def test_node_outside_room_rejected(self):
        d = json.load(open(EXAMPLE))
        d["nodes"]["w1"] = [20, 20]
        with self.assertRaises(ValueError):
            lab_from_dict(d)

    def test_grid_names(self):
        ids = [z.id for z in grid_zones(8, 6, 2)]
        self.assertEqual(ids[:4], ["A1", "A2", "A3", "A4"])


if __name__ == "__main__":
    unittest.main()
