"""CSI tier: frame parsing, breathing, presence, posture, walls, MQTT, bridge."""
import base64
import json
import os
import sys
import tempfile
import time
import unittest
import urllib.request
from collections import Counter

from ravenscope.capture.labsim import LabSimBackend
from ravenscope.capture.mqtt import MqttBackend
from ravenscope.csi import (N_SC, SUBCARRIERS, CsiFrame, CsiProcessor, LinkCsi,
                            PostureClassifier, encode_lltf, frame_from_message,
                            parse_lltf)
from ravenscope.labmodel import LabModel, segments_cross

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import serial_bridge  # noqa: E402

DESK = os.path.join(ROOT, "lab.desk.json")


def simulate(seconds, calib=30.0, posture=None, dt=0.2, **sim):
    """Run the CSI stage over the lab simulator in simulated time.
    Yields (t, truth, out) after calibration, truth in away/walk/<posture>."""
    lab = LabModel.load(DESK)
    sim.setdefault("seed", 3)
    b = LabSimBackend(lab, t0=0, **sim)
    p = CsiProcessor(lab=lab, posture=posture)
    t, done = 0.0, False
    while t < seconds:
        t += dt
        calibrating = t < calib
        if not calibrating and not done:
            p.finalize_calibration()
            done = True
        out = p.update(b.drain_csi(now=t), t, calibrating)
        if calibrating:
            continue
        pos, v = b.walker(t)
        truth = "away" if pos is None else ("walk" if v else b.posture(t))
        yield t, truth, out, b


class Parsing(unittest.TestCase):
    def test_roundtrip_and_layout(self):
        amps = [10 + i for i in range(N_SC)]
        raw = encode_lltf(amps)
        self.assertEqual(len(raw), 128)
        back = parse_lltf(raw)
        self.assertEqual([round(a) for a in back], amps)
        # subcarrier -26 lives at buffer index 38 (64 - 26): imaginary, then real byte
        k = 64 - 26
        self.assertEqual((raw[2 * k], raw[2 * k + 1]), (0, amps[0]))
        # subcarrier +1 at index 1
        self.assertEqual(raw[3], amps[SUBCARRIERS.index(1)])

    def test_negative_iq_and_first_word_invalid(self):
        raw = bytearray(encode_lltf([30.0] * N_SC, [3.0] * N_SC))   # mostly negative real parts
        self.assertAlmostEqual(parse_lltf(bytes(raw))[0], 30.0, delta=1.0)
        raw[2], raw[3] = 0x7F, 0x7F                                   # garbage in subcarrier 1
        fixed = parse_lltf(bytes(raw), first_word_invalid=True)
        self.assertEqual(fixed[SUBCARRIERS.index(1)], fixed[SUBCARRIERS.index(2)])

    def test_message(self):
        raw = encode_lltf([20.0] * N_SC)
        msg = {"csi": base64.b64encode(raw).decode(), "peer": "w2", "rssi": -44, "t": 99}
        f = frame_from_message("w1", msg, 5.0)
        self.assertEqual((f.link, f.rssi, f.tn, f.t), ("w1>w2", -44.0, 99, 5.0))
        self.assertIsNone(frame_from_message("w1", {"csi": "not base64!!"}, 0))
        self.assertIsNone(frame_from_message("w1", {"csi": base64.b64encode(b"short").decode()}, 0))
        self.assertIsNone(frame_from_message("w1", {"rssi": -40}, 0))

    def test_node_clock_wrap_and_reboot(self):
        lc = LinkCsi("w1>hub")
        mk = lambda tn: CsiFrame("w1>hub", 0.0, [1.0] * N_SC, tn=tn)
        self.assertAlmostEqual(lc._time(mk(0xFFFFFF00)), 0xFFFFFF00 / 1e6)
        self.assertAlmostEqual(lc._time(mk(0x100)), (0x100 + (1 << 32)) / 1e6)  # wrapped
        self.assertIsNotNone(lc._time(mk(0x100 - 50)))                              # slightly out of order
        lc2 = LinkCsi("w1>hub")
        lc2._time(mk(10_000_000))
        self.assertIsNone(lc2._time(mk(1_000)))                                     # jumped back: reboot


class Breathing(unittest.TestCase):
    def test_rates(self):
        for bpm in (12, 24):
            got = [o["breathing"]["bpm"] for _, truth, o, _ in
                   simulate(200, pause_s=40, breath_bpm=bpm)
                   if o["breathing"].get("status") == "ok"]
            self.assertGreater(len(got), 100, f"{bpm}/min: too few readings")
            self.assertLess(max(abs(g - bpm) for g in got), 1.0, f"{bpm}/min: {min(got)}..{max(got)}")

    def test_no_breathing_without_a_person(self):
        for _, truth, o, _ in simulate(120, empty_s=1000):
            self.assertNotEqual(o["breathing"].get("status"), "ok")
            self.assertEqual(o["presence"], "empty")

    def test_not_reported_after_leaving_or_while_walking(self):
        prev, since = None, 0.0
        for t, truth, o, _ in simulate(320, pause_s=40, breath_bpm=15, seed=7):
            if truth != prev:
                prev, since = truth, t
            # allow the 1 s motion window to notice that walking started
            if truth in ("away", "walk") and t - since > 1.0:
                self.assertNotEqual(o["breathing"].get("status"), "ok", f"{truth} at {t:.1f}")


class Presence(unittest.TestCase):
    def test_presence_matches_truth(self):
        tally = {}
        for _, truth, o, _ in simulate(300, pause_s=40):
            group = "still" if truth not in ("away", "walk") else truth
            tally.setdefault(group, Counter())[o["presence"]] += 1
        self.assertGreater(tally["walk"]["moving"] / sum(tally["walk"].values()), 0.6)
        still = tally["still"]
        self.assertGreater((still["still"] + still["still (breathing)"]) / sum(still.values()), 0.9)
        away = tally["away"]
        self.assertGreater(away["empty"] / sum(away.values()), 0.9)


class DisturbedCalibration(unittest.TestCase):
    def test_walker_during_calibration(self):
        """The walker enters 8 s before calibration ends (what happened in the
        first real test). The baseline must still come from the quiet part."""
        got, away, disturbed = [], Counter(), 0.0
        for _, truth, o, _ in simulate(260, calib=30.0, empty_s=22, pause_s=40, breath_bpm=15, seed=3):
            disturbed = max(disturbed, o.get("cal_disturbed", 0.0))
            if o["breathing"].get("status") == "ok":
                got.append(o["breathing"]["bpm"])
        self.assertGreater(disturbed, 0.05)                       # it noticed
        self.assertGreater(len(got), 50)
        self.assertLess(max(abs(g - 15) for g in got), 1.0)


class Posture(unittest.TestCase):
    def test_train_then_classify(self):
        pc = PostureClassifier(None)
        lab = LabModel.load(DESK)
        period = LabSimBackend(lab, t0=0, pause_s=25, seed=4).period
        hits = Counter()
        for t, truth, o, b in simulate(period * 2.5, posture=pc, pause_s=25, seed=4):
            held = truth if truth not in ("away", "walk") else None
            if t < period and held and pc._rec is None:
                pc.start_recording(held, 15, now=t)        # ground-truth labels
            if pc._rec and pc._rec[0] != held:
                pc._rec = None
            if t > period and held and o["posture"].get("status") == "ok":
                hits[o["posture"]["label"] == held] += 1
        self.assertTrue(pc.is_trained())
        self.assertGreater(hits[True] / (hits[True] + hits[False]), 0.9, hits)

    def test_save_load_and_clear(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "posture.json")
            pc = PostureClassifier(path)
            pc.examples = [("sitting", {"w1>hub": [0.1] * 13}), ("standing", {"w1>hub": [0.2] * 13})]
            pc.save()
            self.assertEqual(PostureClassifier(path).trained_labels(), {"sitting": 1, "standing": 1})
            pc.clear("sitting")
            self.assertEqual(PostureClassifier(path).trained_labels(), {"standing": 1})
            with self.assertRaises(ValueError):
                pc.start_recording("  ", 10)


class Walls(unittest.TestCase):
    def test_crossing(self):
        lab = LabModel.from_dict({
            "room": {"width": 10, "height": 7}, "hub": {"x": 5, "y": 3.5},
            "nodes": {"w1": {"x": 1, "y": 3.5}, "w2": {"x": 9, "y": 6}, "w3": {"x": 6, "y": 6}},
            "walls": [{"x0": 6, "y0": 4, "x1": 6, "y1": 7}]})
        self.assertFalse(lab.crosses_wall("w1>hub"))
        self.assertTrue(lab.crosses_wall("w2>hub"))
        self.assertFalse(lab.crosses_wall("w3>hub"))          # node sits on the wall's end line
        self.assertEqual(lab.to_dict()["walls"], [{"x0": 6.0, "y0": 4.0, "x1": 6.0, "y1": 7.0}])
        self.assertFalse(segments_cross((0, 0), (1, 1), (1, 1), (2, 0)))   # touching ends
        with self.assertRaises(ValueError):
            LabModel.from_dict({"room": {"width": 1, "height": 1}, "hub": {"x": 0, "y": 0},
                                "nodes": {"w1": {"x": 1, "y": 1}},
                                "walls": [{"x0": 0.5, "y0": 0.5, "x1": 0.5, "y1": 0.5}]})

    def test_through_wall_flag(self):
        p = CsiProcessor(lab=LabModel.load(os.path.join(ROOT, "lab.example.json")))
        self.assertTrue(p.through_wall("w4>hub"))
        self.assertFalse(p.through_wall("w1>hub"))


class FakeClient:
    def username_pw_set(self, *a): pass
    def connect_async(self, *a, **k): pass
    def loop_start(self): pass
    def loop_stop(self): pass
    def disconnect(self): pass
    def subscribe(self, t): pass


class Transport(unittest.TestCase):
    def test_mqtt_csi_queue(self):
        b = MqttBackend(client_factory=FakeClient)
        raw = base64.b64encode(encode_lltf([25.0] * N_SC)).decode()
        self.assertTrue(b.handle_csi("lab/csi/w1/csi",
                                     json.dumps({"csi": raw, "peer": "hub", "t": 1}).encode()))
        self.assertFalse(b.handle_csi("lab/csi/w1/csi", b"{bad"))
        self.assertFalse(b.handle_csi("lab/csi/w1/csi", b'{"rssi": -40}'))
        frames = b.drain_csi()
        self.assertEqual([f.link for f in frames], ["w1>hub"])
        self.assertEqual(b.drain_csi(), [])

    def test_bridge_routes_csi(self):
        serial_bridge.MACS.clear()
        self.assertEqual(serial_bridge.route("# mac w2 m:0a0b0c"), ("mac", None))
        kind, node, body, data = serial_bridge.route('w1 {"csi":"QUJD","peer":"m:0a0b0c","t":7}')
        self.assertEqual((kind, node, data["peer"]), ("csi", "w1", "w2"))
        self.assertEqual(json.loads(body)["peer"], "w2")
        self.assertEqual(serial_bridge.route('w1 {"rssi":-50,"peer":"hub"}')[0], "features")
        self.assertEqual(serial_bridge.route('w1 {"csi":"QUJD","peer":"m:ffffff"}'), (None, None))
        self.assertEqual(serial_bridge.route("# joined, channel 6")[0], "status")


class EngineAndServer(unittest.TestCase):
    def test_live_snapshot_and_vitals_page(self):
        from ravenscope.engine import SensingEngine
        from ravenscope.server import make_server
        import threading
        lab = LabModel.load(DESK)
        with tempfile.TemporaryDirectory() as d:
            csi = CsiProcessor(lab=lab, posture=PostureClassifier(os.path.join(d, "p.json")))
            eng = SensingEngine(LabSimBackend(lab, seed=1), interval=0.05,
                                calibrate_seconds=0.6, mapper=None, csi=csi)
            eng.start()
            srv = make_server(eng, None, port=0, lab=lab)
            threading.Thread(target=srv.serve_forever, daemon=True).start()
            base = f"http://127.0.0.1:{srv.server_address[1]}"
            try:
                time.sleep(1.5)
                snap = eng.get_snapshot()
                self.assertTrue(snap["csi"]["live"])
                self.assertEqual(sorted(l["link"] for l in snap["csi"]["links"]), ["w1>hub", "w2>hub"])
                self.assertGreater(snap["csi"]["rate"], 50)
                with urllib.request.urlopen(base + "/vitals") as r:
                    self.assertIn(b"breathing", r.read().lower())
                req = urllib.request.Request(base + "/api/posture/record", method="POST",
                                             data=b'{"label":"sitting","seconds":5}',
                                             headers={"Content-Type": "application/json"})
                with urllib.request.urlopen(req) as r:
                    self.assertEqual(r.status, 200)
                self.assertIsNotNone(csi.posture._rec)
            finally:
                srv.shutdown()
                srv.server_close()
                eng.stop()


if __name__ == "__main__":
    unittest.main()
