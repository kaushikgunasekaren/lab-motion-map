"""Activity recognition on synthetic two-link RSSI streams, through the engine."""
import json
import math
import os
import random
import tempfile
import threading
import unittest
import urllib.request

from ravenscope.activity import ActivityClassifier, crossing_rate
from ravenscope.capture.base import CaptureBackend, Sample
from ravenscope.engine import SensingEngine

DT = 0.2


class Null(CaptureBackend):
    name = "test"

    def read(self):
        return None


def quiet(rng, base):
    return base + rng.gauss(0, 0.5)


def run(segments, seed=0, model_path=None, calib=20.0, act=None, t0=0.0):
    """segments: list of (seconds, fn(t, rng) -> (w1, w2) offsets in dB).
    Returns the engine after feeding a quiet calibration and the segments."""
    rng = random.Random(seed)
    act = act or ActivityClassifier(model_path=model_path)
    eng = SensingEngine(Null(), interval=DT, calibrate_seconds=calib, activity=act)
    t = t0
    segs = [(calib, lambda t, r: (0, 0))] + list(segments)
    calibrated = False
    for dur, fn in segs:
        t_seg = 0.0
        while t_seg < dur:
            o1, o2 = fn(t_seg, rng)
            s = Sample(ts=t, unit="dBm")
            s.links = {"w1>hub": float(round(quiet(rng, -50) + o1)),
                       "w2>hub": float(round(quiet(rng, -48) + o2))}
            cal = t - t0 < calib
            eng._process(s, cal)
            if not cal and not calibrated:
                for p in eng.procs.values():
                    p.finalize_calibration()
                calibrated = True
            t += DT
            t_seg += DT
    return eng


def walking(t, r):           # deep repeated fades on both links, alternating
    return (-6 * max(0, math.sin(t * 2.2)) + r.gauss(0, 2.5),
            -6 * max(0, math.sin(t * 2.2 + 1.6)) + r.gauss(0, 2.5))


def small(t, r):             # shallow sustained wobble on one link
    return (r.gauss(0, 1.3), 0)


def vigorous(t, r):          # deep and fast
    return (8 * math.sin(t * 2 * math.pi * 1.4) + r.gauss(0, 2), 6 * math.sin(t * 9) + r.gauss(0, 2))


def burst(level_after):
    def fn(t, r):
        if t < 2.0:
            return (-8 + r.gauss(0, 3), -4 + r.gauss(0, 3))
        return (level_after, 0)
    return fn


def still(t, r):
    return (0, 0)


class RulesTest(unittest.TestCase):
    def assertActivity(self, eng, expect):
        self.assertEqual(eng.snapshot.activity, expect, eng.snapshot.activity_feats)
        self.assertEqual(eng.snapshot.activity_source, "rules")

    def test_quiet(self):
        self.assertActivity(run([(12, still)]), "no movement")

    def test_walking(self):
        self.assertActivity(run([(15, walking)]), "walking around")

    def test_small(self):
        self.assertActivity(run([(15, small)]), "small movements")

    def test_vigorous(self):
        self.assertActivity(run([(15, vigorous)]), "vigorous movement")

    def test_passing_through(self):
        self.assertActivity(run([(4, still), (5.5, burst(0))]), "passing through")

    def test_posture_change(self):
        self.assertActivity(run([(4, still), (5.5, burst(-5))]), "posture change")

    def test_crossing_rate_ignores_1db_flicker(self):
        self.assertEqual(crossing_rate([-50, -51, -50, -51, -50, -51] * 5, DT), 0.0)
        self.assertGreater(crossing_rate([-50, -54, -50, -54, -50, -54] * 5, DT), 1.0)


class TrainedTest(unittest.TestCase):
    def test_record_and_classify(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "m.json")
            act = ActivityClassifier(model_path=path)
            # record "typing" (small) then "pacing" (walking), 20 s each
            act.start_recording("typing", 20, now=20.0)
            eng = run([(25, small)], act=act)
            self.assertGreaterEqual(act.trained_labels()["typing"], 10)
            act.start_recording("pacing", 20, now=1025.0)   # after calibration + 5 s still
            run([(5, still), (25, walking)], act=act, t0=1000.0)
            self.assertTrue(act.is_trained(), act.trained_labels())
            self.assertTrue(os.path.exists(path))
            # a fresh classifier loads the examples and recognises walking
            act2 = ActivityClassifier(model_path=path)
            eng = run([(15, walking)], act=act2, seed=7)
            self.assertEqual(eng.snapshot.activity_source, "trained")
            self.assertEqual(eng.snapshot.activity, "pacing")
            act2.clear("pacing")
            self.assertEqual(list(ActivityClassifier(model_path=path).trained_labels()), ["typing"])

    def test_empty_label_rejected(self):
        with self.assertRaises(ValueError):
            ActivityClassifier().start_recording("  ", 10)


class EngineStaleTest(unittest.TestCase):
    def test_unplugged_link_drops_out(self):
        eng = run([(10, walking)])
        s = Sample(ts=999.0, unit="dBm", links={"w2>hub": -48.0})
        eng._process(s, False)
        w1 = [l for l in eng.snapshot.links if l["bssid"] == "w1>hub"][0]
        self.assertTrue(w1["stale"])
        self.assertEqual(w1["energy"], 0.0)

    def test_no_data_state(self):
        eng = run([(10, walking)])
        eng._no_data(1000.0, False)
        self.assertEqual(eng.snapshot.state, "NO DATA")
        self.assertEqual(eng.snapshot.n_links, 0)


class ServerTest(unittest.TestCase):
    def test_record_endpoint(self):
        from ravenscope.server import make_server
        act = ActivityClassifier()
        eng = SensingEngine(Null(), activity=act)
        httpd = make_server(eng, None, port=0)
        th = threading.Thread(target=httpd.serve_forever, daemon=True)
        th.start()
        try:
            port = httpd.server_address[1]

            def post(path, body, ctype="application/json"):
                req = urllib.request.Request(f"http://127.0.0.1:{port}{path}",
                                             data=json.dumps(body).encode(),
                                             headers={"Content-Type": ctype})
                try:
                    with urllib.request.urlopen(req) as r:
                        return r.status
                except urllib.error.HTTPError as e:
                    return e.code
            self.assertEqual(post("/api/activity/record", {"label": "typing", "seconds": 10}), 200)
            self.assertEqual(act._rec[0], "typing")
            self.assertEqual(post("/api/activity/stop", {}), 200)
            self.assertIsNone(act._rec)
            self.assertEqual(post("/api/activity/record", {"label": ""}), 400)
            self.assertEqual(post("/api/activity/record", {"label": "x"}, "text/plain"), 415)
        finally:
            httpd.shutdown()


if __name__ == "__main__":
    unittest.main()
