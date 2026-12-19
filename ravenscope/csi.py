"""CSI tier: through-wall motion, breathing and trained posture from ESP32 CSI.

RSSI is one number per frame in 1 dB steps. Channel State Information (CSI)
is the channel's amplitude and phase on each of the 52 data subcarriers of a
20 MHz Wi-Fi frame, measured by the receiver for every frame it decodes. A
body changes the multipath, and so the shape of that 52-point profile, long
before it moves the total power by a whole dB. That is what makes the three
things below possible on a classic ESP32 (ESP-WROOM-32):

* **Motion, including through a wall.** Each link's normalised amplitude
  profile is binned at 10 Hz. Motion is the mean (over subcarriers) of the
  standard deviation over the last second, relative to the link's own quiet
  level learned during calibration. Walls attenuate the signal but the
  disturbance still changes the profile, so links whose line crosses a wall
  in the lab model (``"walls"``) are flagged as through-wall detections.

* **Breathing.** Chest movement modulates a few subcarriers by a fraction of
  a percent at 0.15-0.6 Hz (9-36 breaths/min). Each subcarrier is band-passed
  as it arrives; once a second the six with the most in-band power are
  sign-aligned and averaged, and a Hann-windowed spectrum over the last 30 s
  gives the rate. A reading is reported only when the person is still (motion
  low for the whole window), the spectrum has one clear peak, and the in-band
  power is well above the empty-room level measured during calibration.
  Expect it to work within a couple of metres of a link line, not across a
  building. Heart rate is not attempted: it needs far cleaner phase than a
  single-antenna ESP32 gives.

* **Posture (trained), not a skeleton.** Keypoint pose from Wi-Fi needs
  multi-antenna research NICs and camera-labelled training data. What a
  couple of ESP32 links can do is tell static postures apart in a room you
  have trained them in: a person standing, sitting or lying leaves a
  different, steady change in each link's profile. Record labelled examples
  on /vitals; a k-nearest-neighbour classifier on the profile change
  (relative to the empty room learned during calibration) takes over once
  two postures have enough examples. Retrain if furniture moves.

Everything is stdlib only, like the rest of RavenScope.

ESP32 CSI format
----------------
With only the legacy long training field enabled (``lltf_en``), the driver
hands over 128 bytes: 64 subcarriers, each as a signed imaginary byte then a
signed real byte, ordered 0..31 then -32..-1. Subcarriers +-1..+-26 carry
data; 0 and +-27..+-32 are null. When ``first_word_invalid`` is set the first
four bytes (subcarriers 0 and 1) are garbage, so subcarrier 1 is copied from
subcarrier 2.
"""

from __future__ import annotations

import base64
import json
import math
import os
import threading
import time
from collections import Counter, deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Tuple

SUBCARRIERS: List[int] = [k for k in range(-26, 27) if k != 0]
N_SC = len(SUBCARRIERS)          # 52
GROUPS = 13                      # posture features: 13 groups of 4 subcarriers
_IDX_SC1 = SUBCARRIERS.index(1)
# Subcarriers next to the centre of the channel are unreliable on the ESP32
# (DC offset, carrier leakage): on real boards they carry a steady ~0.5 Hz
# wobble even in an empty room, right in the breathing band. Breathing uses
# only the others.
BREATH_SC = [i for i, k in enumerate(SUBCARRIERS) if abs(k) > 4]


# ---------------------------------------------------------------------------
# frame parsing
# ---------------------------------------------------------------------------
def _s8(b: int) -> int:
    return b - 256 if b > 127 else b


def _lltf_index(sc: int) -> int:
    return sc if sc >= 0 else 64 + sc


def parse_lltf(raw: bytes, first_word_invalid: bool = False) -> List[float]:
    """Amplitudes of the 52 data subcarriers (-26..-1, 1..26) from an ESP32
    LLTF CSI buffer."""
    if len(raw) < 128:
        raise ValueError(f"need 128 bytes of LLTF CSI, got {len(raw)}")
    amps = []
    for sc in SUBCARRIERS:
        k = _lltf_index(sc)
        im, re = _s8(raw[2 * k]), _s8(raw[2 * k + 1])
        amps.append(math.hypot(re, im))
    if first_word_invalid:
        amps[_IDX_SC1] = amps[_IDX_SC1 + 1]
    return amps


def encode_lltf(amps: List[float], phases: Optional[List[float]] = None) -> bytes:
    """Inverse of parse_lltf, for the simulator and tests."""
    buf = bytearray(128)
    for i, sc in enumerate(SUBCARRIERS):
        ph = phases[i] if phases else 0.0
        re = max(-128, min(127, int(round(amps[i] * math.cos(ph)))))
        im = max(-128, min(127, int(round(amps[i] * math.sin(ph)))))
        k = _lltf_index(sc)
        buf[2 * k] = im & 0xFF
        buf[2 * k + 1] = re & 0xFF
    return bytes(buf)


@dataclass
class CsiFrame:
    link: str                    # "w1>hub", same naming as the RSSI links
    t: float                     # host receive time (s)
    amps: List[float]            # 52 subcarrier amplitudes
    rssi: Optional[float] = None
    tn: Optional[int] = None     # node timestamp, microseconds (uint32, wraps)


def frame_from_message(node: str, data: dict, now: float) -> Optional[CsiFrame]:
    """Build a CsiFrame from a node's JSON message:
    {"csi": "<base64 LLTF>", "peer": "hub", "rssi": -48, "t": 123456789, "fwi": 0}"""
    b64 = data.get("csi")
    if not isinstance(b64, str):
        return None
    try:
        raw = base64.b64decode(b64, validate=True)
        amps = parse_lltf(raw, bool(data.get("fwi", 0)))
    except (ValueError, TypeError):
        return None
    rssi = data.get("rssi")
    rssi = float(rssi) if isinstance(rssi, (int, float)) and not isinstance(rssi, bool) else None
    tn = data.get("t")
    tn = int(tn) if isinstance(tn, (int, float)) and not isinstance(tn, bool) else None
    peer = str(data.get("peer", "hub"))
    return CsiFrame(link=f"{node}>{peer}", t=now, amps=amps, rssi=rssi, tn=tn)


# ---------------------------------------------------------------------------
# small DSP helpers
# ---------------------------------------------------------------------------
class Biquad:
    """2nd-order low/high-pass (RBJ cookbook), transposed direct form II."""
    __slots__ = ("b0", "b1", "b2", "a1", "a2", "z1", "z2")

    def __init__(self, kind: str, fc: float, fs: float, q: float = 0.7071):
        w0 = 2 * math.pi * fc / fs
        c, al = math.cos(w0), math.sin(w0) / (2 * q)
        if kind == "lp":
            b0, b1, b2 = (1 - c) / 2, 1 - c, (1 - c) / 2
        elif kind == "hp":
            b0, b1, b2 = (1 + c) / 2, -(1 + c), (1 + c) / 2
        else:
            raise ValueError(kind)
        a0 = 1 + al
        self.b0, self.b1, self.b2 = b0 / a0, b1 / a0, b2 / a0
        self.a1, self.a2 = -2 * c / a0, (1 - al) / a0
        self.z1 = self.z2 = 0.0

    def step(self, x: float) -> float:
        y = self.b0 * x + self.z1
        self.z1 = self.b1 * x - self.a1 * y + self.z2
        self.z2 = self.b2 * x - self.a2 * y
        return y


def _pct(v: List[float], q: float) -> float:
    s = sorted(v)
    if not s:
        return 0.0
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def _median(v: List[float]) -> float:
    return _pct(v, 0.5)


def spectrum(w: List[float], fs: float, f_lo: float, f_hi: float,
             step: float) -> Tuple[List[float], List[float]]:
    """Power of a Hann-windowed real signal on a frequency grid (direct DFT,
    fine for a few hundred samples and ~100 frequencies)."""
    n = len(w)
    hann = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    x = [a * h for a, h in zip(w, hann)]
    freqs, power = [], []
    f = f_lo
    while f <= f_hi + 1e-9:
        dphi = 2 * math.pi * f / fs
        # rotate a unit phasor instead of calling cos/sin per sample
        cr, ci = math.cos(dphi), math.sin(dphi)
        pr, pi_ = 1.0, 0.0
        re = im = 0.0
        for v in x:
            re += v * pr
            im -= v * pi_
            pr, pi_ = pr * cr - pi_ * ci, pr * ci + pi_ * cr
        freqs.append(f)
        power.append(re * re + im * im)
        f += step
    return freqs, power


# ---------------------------------------------------------------------------
# one link
# ---------------------------------------------------------------------------
class LinkCsi:
    """Bins one link's CSI frames at `fs` Hz and keeps what the motion,
    breathing and posture stages need."""

    def __init__(self, name: str, fs: float = 10.0, window_s: float = 30.0,
                 f_lo: float = 0.15, f_hi: float = 0.6):
        self.name = name
        self.fs = fs
        self.bin_s = 1.0 / fs
        self.window = int(round(window_s * fs))
        self.f_lo, self.f_hi = f_lo, f_hi
        # node clock
        self._tn_prev: Optional[int] = None
        self._tn_wrap = 0
        # current bin
        self._bin: Optional[int] = None
        self._acc = [0.0] * N_SC
        self._acc_n = 0
        self._last_vec: Optional[List[float]] = None
        # history (one entry per bin)
        self.vecs: Deque[List[float]] = deque(maxlen=self.window)
        self.energy_hist: Deque[float] = deque(maxlen=self.window)
        self._filters: List[Tuple[Biquad, Biquad]] = []
        self.fbuf: List[Deque[float]] = []
        self._x0: Optional[List[float]] = None
        self._reset_series()
        # motion
        self._mwin: Deque[List[float]] = deque(maxlen=max(4, int(round(fs))))
        self.raw = 0.0
        self.energy = 0.0
        self.floor = 0.0
        self._cal_raw: List[float] = []
        self._cal_prof: List[List[float]] = []
        self._cal_quiet: List[bool] = []
        self.cal_disturbed = 0.0
        self.noise_sc: Dict[int, float] = {}            # per-subcarrier empty-room in-band power
        self.profile: Optional[List[float]] = None     # empty-room grouped profile
        self.noise_var: Optional[float] = None          # empty-room in-band power
        self.dev = 0.0                                  # profile change vs empty room
        self.dev_floor: Optional[float] = None
        # bookkeeping
        # restart the breathing analysis only on a big movement: within a metre
        # of a board, breathing itself moves the "motion" measure past 0.28
        self.restart_thr = 0.75
        self._still_from = 0
        self.last_seen = 0.0
        self.rssi: Optional[float] = None
        self._arrivals: Deque[float] = deque()
        self.new_bins: List[List[float]] = []
        self.bins_total = 0

    # -- time ----------------------------------------------------------------
    def _time(self, f: CsiFrame) -> Optional[float]:
        """Seconds on the node's clock (unwrapped), or host time if the node
        sent none. Returns None when the node clock jumped back (reboot)."""
        if f.tn is None:
            return f.t
        tn = int(f.tn) & 0xFFFFFFFF
        if self._tn_prev is not None:
            if tn < self._tn_prev:
                if self._tn_prev - tn > 0x80000000:
                    self._tn_wrap += 1 << 32          # genuine wrap
                elif self._tn_prev - tn > 500_000:
                    self._tn_prev = tn                # board rebooted
                    self._tn_wrap = 0
                    return None
                else:
                    return (self._tn_wrap + tn) / 1e6   # slightly out of order
        self._tn_prev = tn
        return (self._tn_wrap + tn) / 1e6

    def _reset_series(self) -> None:
        self.vecs.clear()
        self.energy_hist.clear()
        self._filters = [(Biquad("hp", self.f_lo, self.fs), Biquad("lp", self.f_hi, self.fs))
                         for _ in range(N_SC)]
        self.fbuf = [deque(maxlen=self.window) for _ in range(N_SC)]
        self._x0 = None

    # -- input ---------------------------------------------------------------
    def push(self, f: CsiFrame, calibrating: bool) -> None:
        self.last_seen = f.t
        self._arrivals.append(f.t)
        if f.rssi is not None:
            self.rssi = f.rssi
        t = self._time(f)
        if t is None:
            self._bin = None
            self._reset_series()
            return
        b = int(math.floor(t / self.bin_s))
        if self._bin is None:
            self._bin = b
        elif b < self._bin:
            return                                   # late frame for a closed bin
        elif b > self._bin:
            self._close_bin(calibrating)
            gap = b - self._bin - 1
            if gap > 0:
                if gap <= int(self.fs) and self._last_vec is not None:
                    for _ in range(gap):              # short dropout: hold the level
                        self._add_vec(self._last_vec, calibrating, record=False)
                else:
                    self._reset_series()             # long dropout: start over
            self._bin = b
        for i, a in enumerate(f.amps):
            self._acc[i] += a
        self._acc_n += 1

    def rate(self, now: float) -> float:
        while self._arrivals and self._arrivals[0] < now - 2.0:
            self._arrivals.popleft()
        return len(self._arrivals) / 2.0

    def _close_bin(self, calibrating: bool) -> None:
        if not self._acc_n:
            return
        vec = [a / self._acc_n for a in self._acc]
        self._acc = [0.0] * N_SC
        self._acc_n = 0
        m = sum(vec) / N_SC
        if m <= 0:
            return
        v = [a / m for a in vec]                     # removes AGC / gain steps
        self._add_vec(v, calibrating, record=True)

    def _add_vec(self, v: List[float], calibrating: bool, record: bool) -> None:
        self._last_vec = v
        self.vecs.append(v)
        self.bins_total += 1
        if record and len(self.new_bins) < 30:
            self.new_bins.append(v)
        # band-pass each subcarrier for breathing
        if self._x0 is None:
            self._x0 = list(v)                        # remove the start step
        for k in range(N_SC):
            hp, lp = self._filters[k]
            self.fbuf[k].append(lp.step(hp.step(v[k] - self._x0[k])))
        # motion: spread of each subcarrier over the last second
        self._mwin.append(v)
        if len(self._mwin) >= 4:
            n = len(self._mwin)
            tot = 0.0
            for k in range(N_SC):
                col = [w[k] for w in self._mwin]
                mu = sum(col) / n
                tot += math.sqrt(sum((c - mu) ** 2 for c in col) / n)
            self.raw = tot / N_SC
        if calibrating:
            self._cal_raw.append(self.raw)
            self._cal_prof.append(group_profile(v))
            self.floor = max(_median(self._cal_raw), 1e-3)
            # a bin is quiet unless it is well above the calibration so far;
            # movement during calibration must not become the "empty room"
            self._cal_quiet.append(len(self._cal_raw) < 10 or self.raw <= 2.0 * self.floor)
        floor = max(self.floor, 1e-3)
        excess = max(0.0, self.raw - floor)
        self.energy = 1.0 - math.exp(-excess / (1.5 * floor))
        self.energy_hist.append(self.energy)
        if self.energy >= self.restart_thr:
            # movement: restart the breathing filters at the new level, so the
            # step does not ring through them as a slow fake breath
            self._still_from = self.bins_total
            self._x0 = list(v)
            for hp, lp in self._filters:
                hp.z1 = hp.z2 = lp.z1 = lp.z2 = 0.0

    def finalize_calibration(self) -> None:
        """Learn the empty room from the calibration bins, ignoring the ones
        where something moved (robust statistics, so a short disturbance does
        not inflate every threshold). `cal_disturbed` is the moving fraction."""
        quiet = self._cal_quiet
        self.cal_disturbed = (1.0 - sum(quiet) / len(quiet)) if quiet else 0.0
        q_raw = [r for r, ok in zip(self._cal_raw, quiet) if ok] or self._cal_raw
        if q_raw:
            self.floor = max(_pct(q_raw, 0.75), 1e-3)
        q_prof = [p for p, ok in zip(self._cal_prof, quiet) if ok] or self._cal_prof
        if q_prof:
            self.profile = [_median([p[g] for p in q_prof]) for g in range(GROUPS)]
            # how far a 3 s mean strays from the empty-room profile with nobody
            # there, over windows of consecutive quiet bins; median x 2 is robust
            w = max(1, int(3 * self.fs))
            devs = []
            prof, ok = self._cal_prof, quiet
            for i in range(0, len(prof) - w + 1, max(1, w // 3)):
                if not all(ok[i:i + w]):
                    continue
                chunk = prof[i:i + w]
                m = [sum(p[g] for p in chunk) / w for g in range(GROUPS)]
                devs.append(_rms_diff(m, self.profile))
            self.dev_floor = max(2.0 * _median(devs), 2e-3) if devs else None
        # empty-room in-band power: median over 5 s windows of quiet, settled bins
        n = len(self.fbuf[0])
        ok = quiet[-n:] if quiet else []
        ok = [True] * (n - len(ok)) + ok
        w = int(5 * self.fs)
        start = min(n, int(10 * self.fs))             # let the filters settle first
        powers, per_sc = [], {k: [] for k in BREATH_SC}
        for i in range(start, n - w + 1, w // 2):
            if not all(ok[i:i + w]):
                continue
            pk = {k: sum(x * x for x in list(self.fbuf[k])[i:i + w]) / w for k in BREATH_SC}
            for k, v in pk.items():
                per_sc[k].append(v)
            v = sorted(pk.values(), reverse=True)
            powers.append(sum(v[:6]) / 6)
        if powers:
            self.noise_var = max(_median(powers), 1e-9)
            self.noise_sc = {k: max(_median(v), 1e-9) for k, v in per_sc.items()}
        self._cal_raw, self._cal_prof, self._cal_quiet = [], [], []

    def deviation(self, window_s: float = 3.0) -> float:
        """RMS change of the recent (3 s) grouped profile from the empty room."""
        n = int(window_s * self.fs)
        if self.profile is None or len(self.vecs) < n:
            return 0.0
        recent = list(self.vecs)[-n:]
        mean = [sum(v[i] for v in recent) / n for i in range(N_SC)]
        self.dev = _rms_diff(group_profile(mean), self.profile)
        return self.dev

    # -- breathing -----------------------------------------------------------
    def breathing(self, motion_thr: float, need_s: float = 20.0,
                  conf_thr: float = 0.30, snr_thr: float = 3.0) -> dict:
        # analyse only the still stretch since the last movement
        n = min(len(self.fbuf[0]), self.bins_total - self._still_from)
        need = int(need_s * self.fs)
        if n < need:
            if self.energy_hist and self.energy_hist[-1] >= motion_thr:
                return {"status": "moving"}
            return {"status": "warming", "left": round((need - n) / self.fs, 1)}
        cols = [list(self.fbuf[k])[-n:] for k in range(N_SC)]
        var = [sum(x * x for x in cols[k]) / n for k in range(N_SC)]
        # Pick the subcarriers with the clearest single rhythm, not the most
        # power: close to a board, small body movements put the most power on
        # other subcarriers. Rank the 16 strongest by how much of their band
        # power sits in one peak (spectrum of every 2nd bin, 0.01 Hz steps).
        cand = sorted(BREATH_SC, key=lambda k: var[k], reverse=True)[:16]
        share = {}
        for k in cand:
            fr, pw = spectrum(cols[k][::2], self.fs / 2, self.f_lo, self.f_hi, 0.01)
            tot = sum(pw) or 1e-12
            i = max(range(len(pw)), key=lambda j: pw[j])
            share[k] = sum(p for f, p in zip(fr, pw) if abs(f - fr[i]) <= 0.02) / tot
        top = sorted(cand, key=lambda k: share[k], reverse=True)[:6]
        ref = cols[top[0]]
        w = [0.0] * n
        for k in top:
            col = cols[k]
            sgn = 1.0 if sum(a * b for a, b in zip(col, ref)) >= 0 else -1.0
            sd = math.sqrt(var[k]) or 1.0
            for i, c in enumerate(col):
                w[i] += sgn * c / sd
        freqs, power = spectrum(w, self.fs, self.f_lo, self.f_hi, 0.005)
        total = sum(power) or 1e-12
        ip = max(range(len(power)), key=lambda i: power[i])
        near = sum(p for f, p in zip(freqs, power) if abs(f - freqs[ip]) <= 0.02)
        conf = near / total
        # in-band power against each chosen subcarrier's own empty-room level
        m = min(n, int(10 * self.fs))
        if self.noise_sc:
            snr = sum(var[k] / self.noise_sc[k] for k in top) / len(top)
            snr_now = sum(sum(x * x for x in cols[k][-m:]) / m / self.noise_sc[k]
                          for k in top) / len(top)
        elif self.noise_var:
            snr = sum(var[k] for k in top) / len(top) / self.noise_var
            snr_now = sum(sum(x * x for x in cols[k][-m:]) / m for k in top) / len(top) / self.noise_var
        else:
            snr = snr_now = None
        out = {"bpm": round(60.0 * freqs[ip], 1), "conf": round(conf, 2),
               "snr": round(snr, 1) if snr is not None else None}
        if snr is not None and (snr < snr_thr or snr_now < snr_thr):
            out["status"] = "none"            # nothing above the empty-room level
        elif conf < conf_thr or freqs[ip] < self.f_lo + 0.015:
            out["status"] = "unclear"         # no single peak, or drift at the band edge
        else:
            out["status"] = "ok"
        sd = math.sqrt(sum(x * x for x in w) / n) or 1.0
        step = max(1, n // 150)
        out["wave"] = [round(x / sd, 2) for x in w[::step]]
        return out


def _rms_diff(a: List[float], b: List[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)) / len(a))


def group_profile(v: List[float]) -> List[float]:
    """52 subcarriers -> 13 group means (posture features)."""
    g = N_SC // GROUPS
    return [sum(v[i * g:(i + 1) * g]) / g for i in range(GROUPS)]


# ---------------------------------------------------------------------------
# posture classifier
# ---------------------------------------------------------------------------
class PostureClassifier:
    """k-NN on each link's steady profile change versus the empty room."""

    def __init__(self, model_path: Optional[str] = None, k: int = 5,
                 min_examples: int = 8, window_s: float = 3.0, vote: int = 3):
        self.model_path = model_path
        self.k = k
        self.min_examples = min_examples
        self.window_s = window_s
        self.examples: List[Tuple[str, Dict[str, List[float]]]] = []
        self._rec: Optional[Tuple[str, float, float]] = None
        self._rec_n = 0
        self._votes: Deque[str] = deque(maxlen=vote)
        self._lock = threading.Lock()
        if model_path and os.path.exists(model_path):
            self.load(model_path)

    def features(self, links: Dict[str, LinkCsi]) -> Dict[str, List[float]]:
        out = {}
        for name, lc in links.items():
            n = int(self.window_s * lc.fs)
            if lc.profile is None or len(lc.vecs) < n:
                continue
            recent = list(lc.vecs)[-n:]
            mean = [sum(v[i] for v in recent) / n for i in range(N_SC)]
            prof = group_profile(mean)
            out[name] = [round(p - q, 4) for p, q in zip(prof, lc.profile)]
        return out

    def trained_labels(self) -> Dict[str, int]:
        return dict(Counter(lbl for lbl, _ in self.examples))

    def is_trained(self) -> bool:
        return sum(1 for n in self.trained_labels().values() if n >= self.min_examples) >= 2

    def predict(self, x: Dict[str, List[float]]) -> Tuple[str, float]:
        # scale each (link, group) by its spread over the training examples
        scale: Dict[Tuple[str, int], float] = {}
        cols: Dict[Tuple[str, int], List[float]] = {}
        for _, ex in self.examples:
            for link, vals in ex.items():
                for g, val in enumerate(vals):
                    cols.setdefault((link, g), []).append(val)
        for key, c in cols.items():
            m = sum(c) / len(c)
            sd = math.sqrt(sum((v - m) ** 2 for v in c) / len(c))
            scale[key] = sd if sd > 1e-6 else 1.0
        dists = []
        for lbl, ex in self.examples:
            common = [l for l in x if l in ex]
            if not common:
                continue
            d = sum(((x[l][g] - ex[l][g]) / scale[(l, g)]) ** 2
                    for l in common for g in range(GROUPS)) / len(common)
            dists.append((d, lbl))
        if not dists:
            return "", 0.0
        dists.sort()
        top = Counter(lbl for _, lbl in dists[:self.k])
        lbl, n = top.most_common(1)[0]
        return lbl, n / min(self.k, len(dists))

    def start_recording(self, label: str, seconds: float, now: Optional[float] = None) -> None:
        label = label.strip()[:40]
        if not label:
            raise ValueError("label is empty")
        t = time.time() if now is None else now
        with self._lock:
            self._rec = (label, t, t + self.window_s + float(seconds))
            self._rec_n = 0

    def stop_recording(self) -> None:
        with self._lock:
            self._rec = None
        self.save()

    def clear(self, label: Optional[str] = None) -> None:
        with self._lock:
            self.examples = [e for e in self.examples if label and e[0] != label]
        self.save()

    def update(self, ts: float, x: Dict[str, List[float]], moving: bool) -> dict:
        out = {"label": "", "conf": 0.0, "status": "", "trained": self.trained_labels(),
               "recording": None}
        finished = False
        with self._lock:
            if self._rec:
                label, start, until = self._rec
                if ts <= until:
                    if ts - start >= self.window_s and x and not moving:
                        self.examples.append((label, x))
                        self._rec_n += 1
                    out["recording"] = {"label": label, "left": round(until - ts, 1),
                                        "n": self._rec_n}
                else:
                    self._rec = None
                    finished = True
        if finished:
            self.save()
            out["trained"] = self.trained_labels()
        if not x:
            out["status"] = "no csi"
        elif moving:
            out["status"] = "moving"
            self._votes.clear()
        elif not self.is_trained():
            out["status"] = "untrained"
        else:
            lbl, conf = self.predict(x)
            if lbl:
                self._votes.append(lbl)
                voted, _ = Counter(self._votes).most_common(1)[0]
                out.update(label=voted, conf=round(conf, 2), status="ok")
        return out

    def save(self) -> None:
        if not self.model_path:
            return
        with self._lock:
            data = {"version": 1, "groups": GROUPS, "window_s": self.window_s,
                    "examples": [{"label": l, "x": x} for l, x in self.examples]}
        tmp = self.model_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(data, fh)
        os.replace(tmp, self.model_path)

    def load(self, path: str) -> None:
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        if data.get("groups") != GROUPS:
            raise ValueError(f"{path}: feature layout does not match this version")
        self.examples = [(str(e["label"]), {str(k): [float(v) for v in vals]
                                            for k, vals in e["x"].items()})
                         for e in data.get("examples", [])]


# ---------------------------------------------------------------------------
# the CSI stage the engine calls every tick
# ---------------------------------------------------------------------------
class CsiProcessor:
    def __init__(self, fs: float = 10.0, window_s: float = 30.0,
                 motion_thr: float = 0.28, posture: Optional[PostureClassifier] = None,
                 lab=None, live_s: float = 3.0, smooth: int = 5, dev_k: float = 3.0):
        self.fs = fs
        self.window_s = window_s
        self.motion_thr = motion_thr
        self.posture = posture
        self.lab = lab
        self.live_s = live_s
        self.dev_k = dev_k
        self.links: Dict[str, LinkCsi] = {}
        self._bpm_hist: Deque[float] = deque(maxlen=smooth)
        self._breath: Dict[str, dict] = {}
        self._next_slow = 0.0
        self._posture_out: dict = {}
        self._calibrated = False

    def reset(self) -> None:
        self.links.clear()
        self._bpm_hist.clear()
        self._breath = {}
        self._next_slow = 0.0
        self._posture_out = {}
        self._calibrated = False

    def finalize_calibration(self) -> None:
        for lc in self.links.values():
            lc.finalize_calibration()
        self._calibrated = True

    def through_wall(self, link: str) -> bool:
        return bool(self.lab is not None and hasattr(self.lab, "crosses_wall")
                    and self.lab.crosses_wall(link))

    def update(self, frames: List[CsiFrame], now: float, calibrating: bool) -> dict:
        for f in frames:
            lc = self.links.get(f.link)
            if lc is None:
                lc = self.links[f.link] = LinkCsi(f.link, self.fs, self.window_s)
            lc.push(f, calibrating)

        live = {n: lc for n, lc in self.links.items() if now - lc.last_seen <= self.live_s}
        if not live:
            return {"live": False, "links": [], "energy": 0.0, "rate": 0.0,
                    "breathing": {"status": "no csi"}, "posture": {"status": "no csi"},
                    "bins": {}}
        energy = max(lc.energy for lc in live.values())
        moving = energy >= self.motion_thr

        # breathing and posture once a second
        if now >= self._next_slow:
            self._next_slow = now + 1.0
            self._breath = {n: lc.breathing(self.motion_thr) for n, lc in live.items()}
            for lc in live.values():
                lc.deviation()
            if self.posture is not None and not calibrating:
                self._posture_out = self.posture.update(now, self.posture.features(live), moving)

        best_name, best = "", None
        for n, b in self._breath.items():
            if n in live and b.get("status") == "ok" and (best is None or b["conf"] > best["conf"]):
                best_name, best = n, b
        if calibrating:
            breathing = {"status": "calibrating"}
        elif energy >= 0.75:
            # a big movement: the once-a-second estimate may predate it, drop it now
            self._bpm_hist.clear()
            breathing = {"status": "moving"}
        elif best is not None:
            self._bpm_hist.append(best["bpm"])
            breathing = {"status": "ok", "bpm": round(_median(list(self._bpm_hist)), 1),
                         "conf": best["conf"], "snr": best.get("snr"), "link": best_name,
                         "wave": best.get("wave", [])}
        else:
            self._bpm_hist.clear()
            sts = [b.get("status") for n, b in self._breath.items() if n in live]
            status = ("moving" if "moving" in sts else "warming" if "warming" in sts
                      else "unclear" if "unclear" in sts else "none")
            breathing = {"status": status}
            if status == "warming":
                breathing["left"] = max((b.get("left", 0) for b in self._breath.values()), default=0)

        # a still body leaves a steady change in the profile (so does moved furniture)
        changed = any(lc.dev_floor and lc.dev > self.dev_k * lc.dev_floor for lc in live.values())
        if calibrating:
            presence = "calibrating"
        elif moving:
            presence = "moving"
        elif breathing.get("status") == "ok":
            presence = "still (breathing)"
        elif energy >= 0.10 or changed:
            presence = "still"
        else:
            presence = "empty"

        links_view, bins = [], {}
        for n in sorted(live):
            lc = live[n]
            b = self._breath.get(n, {})
            links_view.append({
                "link": n, "rate": round(lc.rate(now), 1), "energy": round(lc.energy, 3),
                "raw": round(lc.raw, 4), "floor": round(lc.floor, 4),
                "dev": round(lc.dev, 4), "dev_floor": round(lc.dev_floor, 4) if lc.dev_floor else None,
                "rssi": lc.rssi, "through_wall": self.through_wall(n),
                "breath": {k: b[k] for k in ("status", "bpm", "conf", "snr") if k in b},
            })
            if lc.new_bins:
                bins[n] = [[round(x, 3) for x in v] for v in lc.new_bins]
                lc.new_bins = []

        posture = dict(self._posture_out) if self.posture is not None else {"status": "off"}
        if calibrating and self.posture is not None:
            posture = {"status": "calibrating", "trained": self.posture.trained_labels()}

        return {
            "live": True,
            "energy": round(energy, 3),
            "rate": round(sum(lc.rate(now) for lc in live.values()), 1),
            "presence": presence,
            "through_wall": any(l["through_wall"] and l["energy"] >= 0.10 for l in links_view),
            "links": links_view,
            "breathing": breathing,
            "posture": posture,
            "bins": bins,
            "calibrated": self._calibrated,
            # share of calibration time something moved near a link: above
            # ~25 % the empty-room baseline is unreliable, so recalibrate
            "cal_disturbed": round(max((lc.cal_disturbed for lc in live.values()), default=0.0), 2),
        }
