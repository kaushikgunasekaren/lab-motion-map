"""Lab simulator: a virtual walker in a lab model, seen by its node links.

Like ``simulate``, this is for trying the pipeline and the map page without
hardware, not a sensing backend. It produces the same links the ``mqtt``
backend would (``w1>hub`` ...) from the node positions in a lab model.

A walker follows a scripted tour of the zones (walks between zone centres,
pauses, leaves). A link is disturbed when the walker is near the straight
line between its node and the hub, with the same excess-path falloff the
zone mapper assumes, plus 1 dB rounding like a real ESP32 reading.

It also simulates CSI (``drain_csi``), so the CSI page can be tried without
boards: each link has a fixed multipath profile; a walking person adds fast
fluctuations, and while the walker pauses in a zone they hold a posture that
leaves a steady, posture-specific change in the profile (standing, sitting,
lying, in turn by zone) and breathe at ``breath_bpm``. Links that cross a
wall in the lab model see the person 40 % weaker. Frames go through the same
byte encoding and parser as real ESP32 frames.
"""

from __future__ import annotations

import math
import random
import time
from typing import List, Optional, Tuple

from ..csi import N_SC, CsiFrame, encode_lltf, parse_lltf
from ..labmodel import LabModel, excess_path
from .base import CaptureBackend, Sample


class LabSimBackend(CaptureBackend):
    name = "labsim"
    description = "Lab simulator: virtual walker over the lab model (no radio)"
    quantity = "rssi"

    def __init__(self, model: LabModel, seed: Optional[int] = None,
                 speed: float = 1.0, empty_s: float = 40.0,
                 pause_s: float = 6.0, t0: Optional[float] = None,
                 csi_hz: float = 50.0, breath_bpm: float = 15.0):
        """
        empty_s : seconds with nobody in the room at the start of every tour,
                  so calibration sees a quiet room.
        speed   : walking speed in m/s.
        pause_s : time spent standing in each zone.
        """
        if model.hub is None or not model.nodes:
            raise RuntimeError("labsim needs a router and at least one board in the lab model "
                               "(this one is layout-only)")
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
        # CSI
        self.csi_hz = csi_hz
        self.breath_bpm = breath_bpm
        self._csi_t: Optional[float] = None
        r = self.rng

        def smooth(scale):
            a, b = r.uniform(0.1, 0.5), r.uniform(0.4, 0.9)
            pa, pb = r.uniform(0, 6.3), r.uniform(0, 6.3)
            return [scale * (0.6 * math.sin(a * k + pa) + 0.4 * math.sin(b * k + pb))
                    for k in range(N_SC)]

        self._links = [f"{n}>hub" for n in model.nodes]
        self._static = {l: [24.0 * (1.0 + v) for v in smooth(0.35)] for l in self._links}
        self._posture_pat = {l: {p: smooth(0.10) for p in self.POSTURES} for l in self._links}
        self._breath_gain = {l: smooth(1.0) for l in self._links}
        self._walk_ph = {l: [r.uniform(0, 6.3) for _ in range(N_SC)] for l in self._links}
        self._tn0 = {l: r.randrange(0, 1 << 32) for l in self._links}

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

    POSTURES = ("standing", "sitting", "lying")

    def posture(self, t: float) -> Optional[str]:
        """Posture held while pausing in a zone (None when walking or absent)."""
        tt = (t % self.period) - self.empty_s
        if tt < 0:
            return None
        pause = 0
        for a, b, d in self._legs:
            if tt < d:
                return self.POSTURES[pause % 3] if a == b else None
            if a == b:
                pause += 1
            tt -= d
        return None

    def available(self) -> bool:
        return True

    def drain_csi(self, now: Optional[float] = None) -> List[CsiFrame]:
        """Simulated CSI frames for every link since the previous call."""
        now = time.time() if now is None else now
        if self._csi_t is None or now - self._csi_t > 5.0:
            self._csi_t = now - 0.2
        out = []
        step = 1.0 / self.csi_hz
        r = self.rng
        t = self._csi_t
        while t + step <= now:
            t += step
            tt = t - self.t0
            pos, v = self.walker(tt)
            post = self.posture(tt) if pos is not None and v == 0 else None
            for link, node in zip(self._links, self.model.nodes):
                w = 0.0
                if pos is not None:
                    w = math.exp(-excess_path(pos[0], pos[1], self.model.nodes[node],
                                              self.model.hub) / 0.5)
                    if hasattr(self.model, "crosses_wall") and self.model.crosses_wall(link):
                        w *= 0.6
                gain = 1.0 + r.gauss(0, 0.03)              # AGC wobble, cancelled by normalising
                rel = [1.0 + r.gauss(0, 0.015) for _ in range(N_SC)]
                if w > 0:
                    if v > 0:
                        ph = self._walk_ph[link]
                        for k in range(N_SC):
                            rel[k] += w * 0.12 * math.sin(2 * math.pi * 1.8 * tt + ph[k]) \
                                + r.gauss(0, 0.04 * w)
                    if post is not None:
                        pat = self._posture_pat[link][post]
                        bg = self._breath_gain[link]
                        br = math.sin(2 * math.pi * self.breath_bpm / 60.0 * tt)
                        for k in range(N_SC):
                            rel[k] += w * (pat[k] + 0.02 * bg[k] * br)
                amps = [max(0.0, a * x * gain) for a, x in zip(self._static[link], rel)]
                phases = [r.uniform(-math.pi, math.pi)] * N_SC
                raw = encode_lltf(amps, phases)
                tn = (self._tn0[link] + int(tt * 1e6)) & 0xFFFFFFFF
                out.append(CsiFrame(link=link, t=t, amps=parse_lltf(raw),
                                    rssi=float(round(self.base[node])), tn=tn))
        self._csi_t = t
        return out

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
