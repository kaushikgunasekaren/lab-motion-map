import unittest
from ravenscope.mcp_server import room_state, zone_activity, node_health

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


if __name__ == "__main__":
    unittest.main()
