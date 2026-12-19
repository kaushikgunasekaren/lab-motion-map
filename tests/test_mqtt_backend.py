"""Unit tests for the MQTT capture backend (no broker or paho needed)."""
import json
import time
import unittest

from ravenscope.capture.mqtt import MqttBackend


class FakeClient:
    def __init__(self):
        self.subscribed = []

    def username_pw_set(self, *a): pass
    def connect_async(self, *a, **k): pass
    def loop_start(self): pass
    def loop_stop(self): pass
    def disconnect(self): pass
    def subscribe(self, topic): self.subscribed.append(topic)


def msg(rssi, peer=None):
    d = {"rssi": rssi}
    if peer:
        d["peer"] = peer
    return json.dumps(d).encode()


class MqttBackendTest(unittest.TestCase):
    def make(self, **kw):
        return MqttBackend(client_factory=FakeClient, **kw)

    def test_node_becomes_link(self):
        b = self.make()
        self.assertTrue(b.handle("lab/csi/w1/features", msg(-52)))
        s = b.read()
        self.assertEqual(s.links, {"w1>hub": -52.0})
        self.assertEqual(s.ssids["w1>hub"], "w1 \u2192 hub")
        self.assertEqual(s.unit, "dBm")

    def test_peer_and_multiple_nodes(self):
        b = self.make()
        b.handle("lab/csi/w1/features", msg(-52))
        b.handle("lab/csi/w2/features", msg(-60, peer="w1"))
        self.assertEqual(set(b.read().links), {"w1>hub", "w2>w1"})

    def test_bad_payloads_ignored(self):
        b = self.make()
        for payload in (b"not json", b"[1,2]", b'{"rssi":"loud"}', b'{"rssi":true}',
                        b'{"rssi":5}', b'{"rssi":-200}', b'{"other":-50}', b'{"rssi":NaN}'):
            self.assertFalse(b.handle("lab/csi/w1/features", payload), payload)
        self.assertIsNone(b.read())

    def test_status_topic_does_not_create_a_link(self):
        b = self.make(topic="lab/csi/+/features")
        # a retained "online" message is not JSON, and must not break anything
        self.assertFalse(b.handle("lab/csi/w1/status", b"online"))
        self.assertIsNone(b.read())

    def test_silent_node_is_held_then_dropped(self):
        b = self.make(stale_s=1.0)
        b.handle("lab/csi/w1/features", msg(-50), now=time.time() - 0.5)
        self.assertIn("w1>hub", b.read().links)       # still held
        b.handle("lab/csi/w2/features", msg(-50), now=time.time() - 5.0)
        self.assertNotIn("w2>hub", (b.read() or type("S", (), {"links": {}})).links)

    def test_subscribes_on_connect(self):
        b = self.make()
        b.read()                                      # starts the client
        c = b._client
        b._on_connect(c, None, {}, 0)
        self.assertEqual(c.subscribed, ["lab/csi/+/features", "lab/csi/+/csi"])
        self.assertTrue(b.connected)
        b._on_disconnect(c, None, 0)
        self.assertFalse(b.connected)

    def test_topic_without_wildcard_is_inert(self):
        b = self.make(topic="lab/csi/w1/features")
        self.assertFalse(b.handle("lab/csi/w1/features", msg(-50)))


if __name__ == "__main__":
    unittest.main()
