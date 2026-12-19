"""MQTT capture backend: ESP32 nodes -> RavenScope.

Each ESP32 node publishes the signal strength of its own link to the hub
router as a small JSON message on its own topic, e.g.

    lab/csi/w1/features   {"rssi": -51, "peer": "hub"}

The backend subscribes to that topic pattern and turns every (node, peer) pair
into one RavenScope "link", so the existing pipeline (spike removal, baseline,
noise floor, fusion, room state) runs on it unchanged.

Notes
-----
* Needs the optional ``paho-mqtt`` package:  pip install "raven-scope[mqtt]"
* Receive time is used, not the node's clock, because ESP32 clocks are not
  synchronised.
* A node that goes quiet keeps reporting its last value for ``stale_s``
  seconds (6), then is dropped. Holding the value lets that link's motion energy
  settle to zero instead of freezing at whatever it was when the node died.
* Publish at least as fast as the engine samples (default every 0.4 s), or
  readings get repeated between messages.

CSI
---
Nodes running the CSI firmware also publish every frame's channel state on

    lab/csi/w1/csi   {"csi": "<base64 LLTF>", "peer": "hub", "rssi": -48, "t": 123456789}

(see ravenscope/csi.py for the format). Those are queued and handed to the
engine's CSI stage through ``drain_csi()``; the RSSI links above keep working
unchanged, so old RSSI-only nodes and new CSI nodes can be mixed.
"""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from typing import Callable, Dict, List, Optional, Tuple

from ..csi import CsiFrame, frame_from_message
from .base import CaptureBackend, Sample

DEFAULT_TOPIC = "lab/csi/+/features"
DEFAULT_CSI_TOPIC = "lab/csi/+/csi"


class MqttBackend(CaptureBackend):
    name = "mqtt"
    description = "ESP32 nodes publishing link signal strength over MQTT"
    quantity = "rssi"

    def __init__(self, host: str = "127.0.0.1", port: int = 1883,
                 topic: str = DEFAULT_TOPIC, username: Optional[str] = None,
                 password: Optional[str] = None, field: str = "rssi",
                 stale_s: float = 6.0,
                 client_factory: Optional[Callable[[], object]] = None,
                 csi_topic: Optional[str] = DEFAULT_CSI_TOPIC,
                 csi_queue: int = 4000):
        self._host = host
        self._port = int(port)
        self._topic = topic
        self._username = username
        self._password = password
        self._field = field
        self._stale_s = float(stale_s)
        self._factory = client_factory

        parts = topic.split("/")
        # position of the node name in a topic, taken from the '+' wildcard
        self._node_idx = parts.index("+") if "+" in parts else None
        self._csi_topic = csi_topic or None
        cparts = (csi_topic or "").split("/")
        self._csi_node_idx = cparts.index("+") if "+" in cparts else None
        self._csi: "deque[CsiFrame]" = deque(maxlen=csi_queue)
        self.csi_frames = 0

        self._lock = threading.Lock()
        self._latest: Dict[str, Tuple[float, float]] = {}   # link -> (received, value)
        self._client = None
        self.connected = False

    # -- CaptureBackend ----------------------------------------------------
    def available(self) -> bool:
        if self._factory is not None:
            return True
        try:
            import paho.mqtt.client  # noqa: F401
        except Exception:
            return False
        return True

    def read(self) -> Optional[Sample]:
        self._ensure_started()
        now = time.time()
        links: Dict[str, float] = {}
        ssids: Dict[str, str] = {}
        with self._lock:
            for link, (seen, value) in list(self._latest.items()):
                if now - seen > self._stale_s:
                    del self._latest[link]
                    continue
                links[link] = value
                ssids[link] = link.replace(">", " \u2192 ")
        if not links:
            return None
        return Sample(ts=now, links=links, ssids=ssids, primary=None, unit="dBm")

    def drain_csi(self) -> List[CsiFrame]:
        """CSI frames received since the last call (oldest first)."""
        self._ensure_started()
        with self._lock:
            out = list(self._csi)
            self._csi.clear()
        return out

    def handle_csi(self, topic: str, payload: bytes, now: Optional[float] = None) -> bool:
        """Parse one CSI message. Returns True if it queued a frame."""
        parts = topic.split("/")
        if self._csi_node_idx is None or len(parts) <= self._csi_node_idx:
            return False
        try:
            data = json.loads(payload)
        except Exception:
            return False
        if not isinstance(data, dict):
            return False
        f = frame_from_message(parts[self._csi_node_idx], data,
                               now if now is not None else time.time())
        if f is None:
            return False
        with self._lock:
            self._csi.append(f)
            self.csi_frames += 1
        return True

    def close(self) -> None:
        c = self._client
        self._client = None
        if c is None:
            return
        try:
            c.loop_stop()
            c.disconnect()
        except Exception:
            pass

    # -- message handling (also used directly by tests) --------------------
    def handle(self, topic: str, payload: bytes, now: Optional[float] = None) -> bool:
        """Parse one MQTT message. Returns True if it updated a link."""
        try:
            data = json.loads(payload)
        except Exception:
            return False
        if not isinstance(data, dict):
            return False

        parts = topic.split("/")
        if self._node_idx is None or len(parts) <= self._node_idx:
            return False
        node = parts[self._node_idx]

        value = data.get(self._field)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return False
        value = float(value)
        if not math.isfinite(value):
            return False
        if self._field == "rssi" and not (-127.0 <= value <= 0.0):
            return False

        peer = str(data.get("peer", "hub"))
        link = f"{node}>{peer}"
        with self._lock:
            self._latest[link] = (now if now is not None else time.time(), value)
        return True

    # -- connection --------------------------------------------------------
    def _ensure_started(self) -> None:
        if self._client is not None:
            return
        client = self._make_client()
        if self._username:
            client.username_pw_set(self._username, self._password)
        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        self._client = client
        client.connect_async(self._host, self._port, keepalive=30)
        client.loop_start()          # also reconnects on its own

    def _make_client(self):
        if self._factory is not None:
            return self._factory()
        import paho.mqtt.client as mqtt
        try:
            return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        except AttributeError:       # paho-mqtt 1.x
            return mqtt.Client()

    def _on_connect(self, client, userdata, flags, rc, *rest) -> None:
        failed = rc.is_failure if hasattr(rc, "is_failure") else rc != 0
        self.connected = not failed
        if not failed:
            client.subscribe(self._topic)     # re-subscribe after every reconnect
            if self._csi_topic:
                client.subscribe(self._csi_topic)

    def _on_disconnect(self, client, userdata, *rest) -> None:
        self.connected = False

    def _on_message(self, client, userdata, msg) -> None:
        if self._csi_topic and _topic_matches(self._csi_topic, msg.topic):
            self.handle_csi(msg.topic, msg.payload)
        else:
            self.handle(msg.topic, msg.payload)


def _topic_matches(pattern: str, topic: str) -> bool:
    """MQTT wildcard match ('+' one level, '#' the rest)."""
    p, t = pattern.split("/"), topic.split("/")
    for i, part in enumerate(p):
        if part == "#":
            return True
        if i >= len(t) or (part != "+" and part != t[i]):
            return False
    return len(p) == len(t)
