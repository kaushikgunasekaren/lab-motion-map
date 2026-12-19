import unittest
from ravenscope.mcp_server import room_state, zone_activity, node_health, vitals

S = {"state": "ACTIVE", "energy": 0.9, "calibrating": False, "dwell": 3.0,
     "n_links": 2, "n_reliable": 1, "zones": {"B1": 0.8, "B2": 0.3, "A1": 0.0},
     "top_zone": "B1", "top_zone_conf": 0.6,
     "links": [{"bssid": "w1>hub", "rssi": -50, "energy": 0.9, "floor": 0.4, "reliable": True},
               {"bssid": "w2>hub", "rssi": -60, "energy": 0.0, "floor": 0.4, "reliable": False}]}


class T(unittest.TestCase):
    def test_room(self):
        r = room_state(S)
        self.assertTrue(r["occupied_likely"])
        r = room_state({**S, "state": "STILL"})
        self.assertFalse(r["occupied_likely"])

    def test_zones(self):
        z = zone_activity(S)
        self.assertEqual(z["top_zone"], "B1")
        self.assertEqual([x["zone"] for x in z["zones"]], ["B1", "B2"])
        self.assertFalse(zone_activity({**S, "zones": {}})["available"])

    def test_health(self):
        self.assertEqual(node_health(S)["unreliable"], ["w2>hub"])

    def test_labmodel_zones_and_vitals(self):
        s = {**S, "zones": [{"name": "Bench A", "score": 0.7}, {"name": "Door", "score": 0.1}],
             "zone": "Bench A", "zone_conf": 0.8}
        s.pop("top_zone"); s.pop("top_zone_conf")
        z = zone_activity(s)
        self.assertEqual((z["top_zone"], z["confidence"]), ("Bench A", 0.8))
        self.assertFalse(vitals(S)["available"])
        v = vitals({**S, "csi": {"live": True, "presence": "still (breathing)", "through_wall": True,
                                 "breathing": {"status": "ok", "bpm": 14.5},
                                 "posture": {"status": "ok", "label": "sitting"}, "links": []}})
        self.assertEqual((v["breathing_per_min"], v["posture"], v["through_wall_motion"]),
                         (14.5, "sitting", True))


if __name__ == "__main__":
    unittest.main()
