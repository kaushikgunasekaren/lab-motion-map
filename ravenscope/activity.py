"""Activity recognition on the RSSI tier: what kind of movement, not just how much.

RSSI at a few readings per second, in 1 dB steps, cannot see limbs or
breathing. What it can see is the *shape* of the disturbance over a few
seconds, and different activities leave different shapes:

  * walking around      -> sustained, deep, repeated fades on the links
  * passing through     -> one short burst that ends
  * posture change      -> a burst, then the level settles somewhere new
                           (sat down, stood up, or an object moved)
  * small movements     -> sustained but shallow: working at a bench, fidgeting
  * vigorous movement   -> sustained, deep and fast (exercise, waving, lifting)
  * no movement         -> nothing above the noise floor: an empty room or a
                           person keeping still (RSSI cannot tell these apart)

Each link's quiet-room behaviour is learned during calibration and
subtracted, so only disturbance beyond the link's normal flicker counts.
"Moving" is judged from each reading's distance to a rolling median of its
neighbours, not from RavenScope's slow baseline, so a level that settles
somewhere new reads as still within a second or two.

Features are computed over a sliding window (default 8 s) and fed to fixed
rules. Because the right thresholds depend on the room, the links and where
people stand, you can also record labelled examples ("walking", "typing", ...)
and a k-nearest-neighbour classifier trained on them takes over once at least
two activities have enough examples. Labels then are whatever you recorded.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import Counter, deque
from typing import Deque, Dict, List, Optional, Tuple

# feature order used by the trained classifier
FEATURES = ["e_mean", "e_max", "busy", "tail_sd", "p2p", "shift", "rate", "n_active"]

RULE_LABELS = ["no movement", "small movements", "walking around",
               "vigorous movement", "passing through", "posture change"]


def _median(v: List[float]) -> float:
    s = sorted(v)
    n = len(s)
    if not n:
        return 0.0
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def _pct(v: List[float], q: float) -> float:
    s = sorted(v)
    if not s:
        return 0.0
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def _stdev(v: List[float]) -> float:
    if len(v) < 2:
        return 0.0
    m = sum(v) / len(v)
    return math.sqrt(sum((x - m) ** 2 for x in v) / len(v))


def wobble_mask(series: List[float], half: int = 3, thr: float = 1.5,
                grow: int = 3) -> List[bool]:
    """True where the signal is moving: the reading strays >= thr dB from the
    rolling median of its neighbours, widened by `grow` samples each side.
    Uses no slow baseline, so a level that has settled somewhere new reads
    as still within a second or two."""
    n = len(series)
    hot = [abs(series[i] - _median(series[max(0, i - half):i + half + 1])) >= thr
           for i in range(n)]
    out = [False] * n
    for i, h in enumerate(hot):
        if h:
            for j in range(max(0, i - grow), min(n, i + grow + 1)):
                out[j] = True
    return out


def crossing_rate(series: List[float], dt: float, hyst: float = 1.0) -> float:
    """Swings per second around the window mean, with +-hyst dB hysteresis so
    1 dB quantisation flicker does not count as movement."""
    if len(series) < 4 or dt <= 0:
        return 0.0
    m = sum(series) / len(series)
    side, n = 0, 0
    for x in series:
        d = x - m
        s = 1 if d > hyst else (-1 if d < -hyst else 0)
        if s and side and s != side:
            n += 1
        if s:
            side = s
    return n / (len(series) * dt)


class ActivityClassifier:
    def __init__(self, window_s: float = 8.0, edge_s: float = 2.0,
                 motion_thr: float = 0.30, model_path: Optional[str] = None,
                 k: int = 5, min_examples: int = 10, vote: int = 5):
        self.window_s = window_s
        self.edge_s = edge_s
        self.motion_thr = motion_thr
        self.model_path = model_path
        self.k = k
        self.min_examples = min_examples
        self._links: Dict[str, Deque[Tuple[float, float, float]]] = {}
        self._fused: Deque[Tuple[float, float]] = deque()
        self._votes: Deque[str] = deque(maxlen=vote)
        self._lock = threading.Lock()
        self.examples: List[Tuple[str, List[float]]] = []
        self._rec: Optional[Tuple[str, float, float]] = None   # (label, start, until)
        self._rec_n = 0
        self._cal: Dict[str, List[Tuple[float, float]]] = {}   # readings while calibrating
        self.quiet: Dict[str, Dict[str, float]] = {}            # per-link quiet profile
        self._was_cal = False
        if model_path and os.path.exists(model_path):
            self.load(model_path)

    def reset(self) -> None:
        """Drop the signal history and quiet profile (keeps recorded examples)."""
        self._links.clear()
        self._fused.clear()
        self._votes.clear()
        self._cal = {}
        self.quiet = {}
        self._was_cal = False

    # -- features ----------------------------------------------------------
    def push(self, ts: float, links: Dict[str, Tuple[float, float]], fused: float) -> None:
        """links: name -> (clean RSSI dB, motion energy), only live links."""
        cut = ts - self.window_s
        for name, (clean, energy) in links.items():
            dq = self._links.setdefault(name, deque())
            dq.append((ts, clean, energy))
        for name in list(self._links):
            dq = self._links[name]
            while dq and dq[0][0] < cut:
                dq.popleft()
            if not dq:
                del self._links[name]
        self._fused.append((ts, fused))
        while self._fused and self._fused[0][0] < cut:
            self._fused.popleft()

    def _raw(self, pts: List[Tuple[float, float]], dt: float, thr: float) -> Dict[str, float]:
        """Raw features of one link's (ts, rssi) points in one window."""
        rssi = [c for _, c in pts]
        ts = [t for t, _ in pts]
        t0, t1 = ts[0], ts[-1]
        head = [c for t, c in zip(ts, rssi) if t <= t0 + self.edge_s]
        end = [c for t, c in zip(ts, rssi) if t >= t1 - self.edge_s]
        mask = wobble_mask(rssi, thr=thr)
        return {
            "p2p": _pct(rssi, 0.9) - _pct(rssi, 0.1),
            # means, not medians: a link flipping between two levels would
            # make medians jump by the whole step
            "shift": abs(sum(end) / len(end) - sum(head) / len(head)),
            "tail_sd": _stdev(end),
            "rate": crossing_rate(rssi, dt, hyst=max(1.0, thr / 2)),
            "busy": sum(mask) / len(mask),
        }

    def calibrate(self, dt: float) -> None:
        """Learn each link's quiet-room behaviour from the readings collected
        while calibrating. Many ESP32s flip between two RSSI levels a few dB
        apart with nobody moving; without this that flicker reads as motion."""
        self.quiet = {}
        for name, pts in self._cal.items():
            if len(pts) < 10:
                continue
            rssi = [c for _, c in pts]
            dev = sorted(abs(rssi[i] - _median(rssi[max(0, i - 3):i + 4]))
                         for i in range(len(rssi)))
            thr = max(1.5, dev[int(0.95 * (len(dev) - 1))] + 0.5)
            wins = []
            i = 0
            while i < len(pts):
                w = [p for p in pts[i:] if p[0] < pts[i][0] + self.window_s]
                if w[-1][0] - w[0][0] >= 0.6 * self.window_s:
                    wins.append(self._raw(w, dt, thr))
                i += max(1, int(1.0 / max(dt, 1e-3)))
            q = {k: _pct([w[k] for w in wins], 0.9) for k in wins[0]} if wins else {}
            q["thr"] = thr
            self.quiet[name] = q
        self._cal = {}

    def features(self) -> Optional[Dict[str, float]]:
        if len(self._fused) < 6:
            return None
        ts0, ts1 = self._fused[0][0], self._fused[-1][0]
        span = ts1 - ts0
        if span < 0.6 * self.window_s:
            return None
        dt = span / max(1, len(self._fused) - 1)
        fe = [e for _, e in self._fused]

        agg = {"p2p": 0.0, "shift": 0.0, "tail_sd": 0.0, "rate": 0.0, "busy": 0.0}
        n_active = 0
        for name, dq in self._links.items():
            if len(dq) < 6:
                continue
            q = self.quiet.get(name, {})
            raw = self._raw([(t, c) for t, c, _ in dq], dt, q.get("thr", 1.5))
            # score only what exceeds this link's quiet-room level
            for k in agg:
                agg[k] = max(agg[k], max(0.0, raw[k] - q.get(k, 0.0)))
            if raw["busy"] - q.get("busy", 0.0) >= 0.3:
                n_active += 1
        return {
            "e_mean": sum(fe) / len(fe),
            "e_max": max(fe),
            "busy": agg["busy"],
            "tail_sd": agg["tail_sd"],
            "p2p": agg["p2p"],
            "shift": agg["shift"],
            "rate": agg["rate"],
            "n_active": float(n_active),
        }

    # -- rules -------------------------------------------------------------
    def rules(self, f: Dict[str, float]) -> str:
        if f["busy"] < 0.1 and f["p2p"] < 3.0:
            return "no movement"
        # a burst that has ended: the last 2 s are steady again
        if f["tail_sd"] < 1.0 and f["busy"] < 0.6 and f["p2p"] >= 5.0:
            return "posture change" if f["shift"] >= 3.0 else "passing through"
        if f["busy"] >= 0.6 and (f["rate"] >= 2.0 or f["p2p"] >= 12.0):
            return "vigorous movement"
        if f["busy"] >= 0.5 and f["p2p"] >= 5.0:
            return "walking around"
        if f["busy"] < 0.1:
            return "no movement"
        return "small movements"

    # -- trained classifier --------------------------------------------------
    def trained_labels(self) -> Dict[str, int]:
        return dict(Counter(lbl for lbl, _ in self.examples))

    def is_trained(self) -> bool:
        ok = [l for l, n in self.trained_labels().items() if n >= self.min_examples]
        return len(ok) >= 2

    def _scale(self) -> List[float]:
        cols = list(zip(*[v for _, v in self.examples]))
        out = []
        for c in cols:
            m = sum(c) / len(c)
            sd = math.sqrt(sum((x - m) ** 2 for x in c) / len(c))
            out.append(sd if sd > 1e-6 else 1.0)
        return out

    def knn(self, f: Dict[str, float]) -> Tuple[str, float]:
        x = [f[k] for k in FEATURES]
        sc = self._scale()
        d = sorted((sum(((a - b) / s) ** 2 for a, b, s in zip(x, v, sc)), lbl)
                   for lbl, v in self.examples)
        top = Counter(lbl for _, lbl in d[:self.k])
        lbl, n = top.most_common(1)[0]
        return lbl, n / min(self.k, len(d))

    # -- recording -----------------------------------------------------------
    def start_recording(self, label: str, seconds: float, now: Optional[float] = None) -> None:
        label = label.strip()[:40]
        if not label:
            raise ValueError("label is empty")
        with self._lock:
            t = now if now is not None else time.time()
            self._rec = (label, t, t + 0.5 * self.window_s + float(seconds))
            self._rec_n = 0

    def stop_recording(self) -> None:
        with self._lock:
            self._rec = None
        self.save()

    def clear(self, label: Optional[str] = None) -> None:
        """Forget one activity's examples, or all of them."""
        with self._lock:
            self.examples = [e for e in self.examples if label and e[0] != label]
        self.save()

    # -- per tick --------------------------------------------------------------
    def update(self, ts: float, links: Dict[str, Tuple[float, float]], fused: float,
               calibrating: bool, state: str = "") -> dict:
        self.push(ts, links, fused)
        if calibrating:
            for name, (clean, _) in links.items():
                self._cal.setdefault(name, []).append((ts, clean))
            self._was_cal = True
        elif self._was_cal:
            self._was_cal = False
            n = len(self._fused)
            dt = (self._fused[-1][0] - self._fused[0][0]) / max(1, n - 1) if n > 1 else 0.2
            self.calibrate(dt)
        out = {"activity": "", "activity_source": "", "activity_conf": 0.0,
               "activity_feats": {}, "activity_rule": "",
               "recording": None, "trained": self.trained_labels()}
        if calibrating:
            out["activity"] = "calibrating"
            return out
        f = self.features()
        if f is None:
            out["activity"] = "warming up"
            return out
        # the calibrated energy detector is the better judge of "nothing at all"
        rule = "no movement" if state == "EMPTY" else self.rules(f)
        out["activity_rule"] = rule
        out["activity_feats"] = {k: round(v, 3) for k, v in f.items()}

        finished = False
        with self._lock:
            if self._rec:
                label, start, until = self._rec
                if ts <= until:
                    # skip windows still holding data from before recording began
                    if ts - start >= 0.5 * self.window_s:
                        self.examples.append((label, [f[k] for k in FEATURES]))
                        self._rec_n += 1
                    out["recording"] = {"label": label, "left": round(until - ts, 1),
                                        "n": self._rec_n}
                else:
                    self._rec = None
                    finished = True
        if finished:
            self.save()
        out["trained"] = self.trained_labels()

        if self.is_trained():
            lbl, conf = self.knn(f)
            src = "trained"
        else:
            lbl, conf, src = rule, 0.0, "rules"
        self._votes.append(lbl)
        voted, n = Counter(self._votes).most_common(1)[0]
        out["activity"] = voted
        out["activity_source"] = src
        out["activity_conf"] = round(conf if src == "trained" else n / len(self._votes), 2)
        return out

    # -- persistence -------------------------------------------------------------
    def save(self) -> None:
        if not self.model_path:
            return
        with self._lock:
            data = {"features": FEATURES, "window_s": self.window_s,
                    "examples": [{"label": l, "x": [round(v, 4) for v in x]}
                                 for l, x in self.examples]}
        tmp = self.model_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(data, fh)
        os.replace(tmp, self.model_path)

    def load(self, path: str) -> None:
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        if data.get("features") != FEATURES:
            raise ValueError(f"{path}: feature list does not match this version")
        self.examples = [(e["label"], [float(v) for v in e["x"]])
                         for e in data.get("examples", [])]
