"""Lab simulator: a virtual walker in a lab model, seen by its node links.

Like ``simulate``, this is for trying the pipeline and the map page without
hardware, not a sensing backend. It produces the same links the ``mqtt``
backend would (``w1>hub`` ...) from the node positions in a lab model.

A walker follows a scripted tour of the zones (walks between zone centres,
pauses, leaves). A link is disturbed when the walker is near the straight
line between its node and the hub, with the same excess-path falloff the
zone mapper assumes, plus 1 dB rounding like a real ESP32 reading.
"""

from __future__ import annotations

import math
import random
import time
from typing import List, Optional, Tuple

from ..labmodel import LabModel, excess_path
from .base import CaptureBackend, Sample


class LabSimBackend(CaptureBackend):
    name = "labsim"
    description = "Lab simulator: virtual walker over the lab model (no radio)"
    quantity = "rssi"

    def __init__(self, model: LabModel, seed: Optional[int] = None,
                 speed: float = 1.0, empty_s: float = 40.0,
                 pause_s: float = 6.0, t0: Optional[float] = None):
        """
        empty_s : seconds with nobody in the room at the start of every tour,
                  so calibration sees a quiet room.
        speed   : walking speed in m/s.
        pause_s : time spent standing in each zone.
        """
        self.model = model
        self.rng = random.Random(seed)
        self.speed = speed
        self.pause_s = pause_s
        self.empty_s = empty_s
        self.t0 = time.time() if t0 is None else t0
        self.base = {n: -45.0 - self.rng.uniform(0, 20) for n in model.nodes}
        self.drift = {n: 0.0 for n in model.nodes}
        self._legs = self._plan()
        self.period = self.empty_s + sum(d for _, _, d in self._legs)

    # tour: list of (start point, end point, duration)
    def _plan(self) -> List[Tuple[Tuple[float, float], Tuple[float, float], float]]:
        m = self.model
        pts = [((z.x0 + z.x1) / 2, (z.y0 + z.y1) / 2) for z in m.zones] or \
              [(m.width * 0.25, m.height * 0.5), (m.width * 0.75, m.height * 0.5)]
        door = (0.0, m.height / 2)
        route = [door] + pts + [door]
        legs = []
        for a, b in zip(route, route[1:]):
            legs.append((a, b, math.hypot(b[0] - a[0], b[1] - a[1]) / self.speed))
            if b != door:
                legs.append((b, b, self.pause_s))
        return legs

    def walker(self, t: float) -> Tuple[Optional[Tuple[float, float]], float]:
        """Walker position and speed (m/s) at t seconds; None when absent."""
        tt = (t % self.period) - self.empty_s
        if tt < 0:
            return None, 0.0
        for a, b, d in self._legs:
            if tt < d:
                f = tt / d if d > 0 else 1.0
                moving = a != b
                return ((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f),
                        self.speed if moving else 0.0)
            tt -= d
        return None, 0.0

    def available(self) -> bool:
        return True

    def read(self) -> Optional[Sample]:
        now = time.time()
        t = now - self.t0
        pos, v = self.walker(t)
        s = Sample(ts=now, unit="dBm")
        for node, npos in self.model.nodes.items():
            d = self.drift[node] + self.rng.gauss(0, 0.03)
            self.drift[node] = max(-2.0, min(2.0, d))
            val = self.base[node] + self.drift[node] + self.rng.gauss(0, 0.5)
            if pos is not None:
                w = math.exp(-excess_path(pos[0], pos[1], npos, self.model.hub) / 0.5)
                # a walker makes deep fast fades; someone standing barely registers
                inten = 0.15 + 0.85 * min(1.0, v)
                val += w * inten * (-3.0 + self.rng.gauss(0, 4.0))
            link = f"{node}>hub"
            s.links[link] = float(round(val))          # 1 dB steps, like the ESP32
            s.ssids[link] = f"{node} → hub"
        return s
