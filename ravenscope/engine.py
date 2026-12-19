"""The sensing engine: the loop that turns WiFi readings into room state.

Runs in a background thread. Each tick it:
  1. reads a Sample from the capture backend,
  2. updates per-AP DSP (Hampel -> baseline -> motion energy -> coherence),
  3. fuses links into one room-energy value + coarse sector,
  4. drives the room state machine + anomaly detector,
  5. logs to SQLite and updates an atomic snapshot for the web UI.

When the backend also delivers CSI (``drain_csi``), the CSI stage runs on the
same tick: its per-link motion energy (far more sensitive than RSSI, and it
works through walls) joins the fusion and the zone map, and its breathing,
static-presence and posture results go into ``snapshot.csi``. A room the RSSI
tier calls EMPTY is shown as STILL when CSI finds a still person in it.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

from .capture import CaptureBackend
from .dsp import AnomalyZScore, LinkProcessor, LinkStats
from .fusion import dominant_sector, fuse_energy, sector_energies
from .state import RoomState, StateConfig
from .store import Store

_SECTOR_NAMES = ["left", "center", "right"]


@dataclass
class Snapshot:
    ts: float = 0.0
    energy: float = 0.0
    z: float = 0.0
    state: str = "EMPTY"
    dwell: float = 0.0
    n_links: int = 0
    n_reliable: int = 0
    calibrating: bool = True
    calib_remaining: float = 0.0
    backend: str = ""
    backend_desc: str = ""
    unit: str = "dBm"
    sector: str = ""
    sector_conf: float = 0.0
    sectors: List[float] = field(default_factory=list)
    links: List[dict] = field(default_factory=list)
    thresholds: dict = field(default_factory=dict)
    ruview_note: str = ""
    ruview_installed: bool = False
    # zone map (only when a lab model is loaded)
    zone: str = ""
    zone_conf: float = 0.0
    zones: List[dict] = field(default_factory=list)
    heat: List[float] = field(default_factory=list)
    grid: List[int] = field(default_factory=list)
    peak: Optional[List[float]] = None
    # activity (what kind of movement), RSSI tier
    activity: str = ""
    activity_source: str = ""
    activity_conf: float = 0.0
    activity_rule: str = ""
    activity_feats: dict = field(default_factory=dict)
    recording: Optional[dict] = None
    trained: dict = field(default_factory=dict)
    # CSI tier (breathing, through-wall motion, posture); empty without CSI
    csi: dict = field(default_factory=dict)
    occupancy_note: str = ""

    def to_dict(self) -> dict:
        return self.__dict__.copy()


class SensingEngine:
    def __init__(self, backend: CaptureBackend, store: Optional[Store] = None,
                 interval: float = 0.4, calibrate_seconds: float = 30.0,
                 state_cfg: Optional[StateConfig] = None,
                 ruview_note: str = "", ruview_installed: bool = False,
                 mapper=None, activity=None, csi=None, min_floor: float = 0.3):
        self.backend = backend
        self.mapper = mapper          # labmodel.ZoneMapper, optional
        self.activity = activity      # activity.ActivityClassifier, optional
        self.csi = csi                # csi.CsiProcessor, optional
        # lowest RSSI noise floor believed; fixed nodes with integer-dB RSSI
        # flicker by 1 dB in an empty room, so the cli passes 0.6 for mqtt
        self.min_floor = min_floor
        self.store = store
        self.interval = interval
        self.calibrate_seconds = calibrate_seconds
        self.procs: Dict[str, LinkProcessor] = {}
        self.order: List[str] = []
        self.room = RoomState(state_cfg)
        self.anomaly = AnomalyZScore()
        self.snapshot = Snapshot(backend=backend.name,
                                 backend_desc=backend.description,
                                 ruview_note=ruview_note,
                                 ruview_installed=ruview_installed)
        self._stop = threading.Event()
        self._recal = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._listeners: List[Callable[[dict], None]] = []
        self._t_start = 0.0
        self._zone_prev = ""
        self._act_prev = ""
        self._last_data = 0.0
        self.no_data_s = 5.0          # seconds without readings before NO DATA

    # -- lifecycle ---------------------------------------------------------
    def start(self) -> None:
        self._t_start = time.time()
        self._last_data = self._t_start
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def recalibrate(self) -> None:
        """Forget every link's baseline and noise floor and learn the quiet
        room again (applied by the engine thread on its next tick)."""
        self._recal.set()

    def add_listener(self, fn: Callable[[dict], None]) -> None:
        with self._lock:
            self._listeners.append(fn)

    def remove_listener(self, fn: Callable[[dict], None]) -> None:
        with self._lock:
            if fn in self._listeners:
                self._listeners.remove(fn)

    def get_snapshot(self) -> dict:
        with self._lock:
            return self.snapshot.to_dict()

    # -- main loop ---------------------------------------------------------
    def _run(self) -> None:
        calib_done = False
        while not self._stop.is_set():
            tick = time.time()
            if self._recal.is_set():
                self._recal.clear()
                self.procs.clear()
                self.order.clear()
                self.room = RoomState(self.room.cfg)
                self.anomaly = AnomalyZScore()
                if self.activity is not None:
                    self.activity.reset()
                if self.csi is not None:
                    self.csi.reset()
                self._t_start = tick
                calib_done = False
                self._emit_event("transition", "recalibrating", tick)
            elapsed = tick - self._t_start
            calibrating = elapsed < self.calibrate_seconds

            sample = None
            try:
                sample = self.backend.read()
            except Exception:
                sample = None

            csi_out = None
            if self.csi is not None and hasattr(self.backend, "drain_csi"):
                try:
                    frames = self.backend.drain_csi()
                except Exception:
                    frames = []
                csi_out = self.csi.update(frames, tick, calibrating)

            if sample and sample.links:
                self._last_data = tick
                self._process(sample, calibrating, csi_out)
            elif tick - self._last_data > self.no_data_s:
                self._no_data(tick, calibrating)

            if not calibrating and not calib_done:
                for p in self.procs.values():
                    p.finalize_calibration()
                if self.csi is not None:
                    self.csi.finalize_calibration()
                calib_done = True

            # pace the loop
            dt = time.time() - tick
            time.sleep(max(0.0, self.interval - dt))

    def _process(self, sample, calibrating: bool, csi_out: Optional[dict] = None) -> None:
        for bssid, rssi in sample.links.items():
            if bssid not in self.procs:
                self.procs[bssid] = LinkProcessor(
                    bssid, ssid=sample.ssids.get(bssid, ""),
                    min_floor=self.min_floor)
                self.order.append(bssid)
            self.procs[bssid].push(rssi, calibrating)

        # A link the backend no longer reports (node unplugged, out of range)
        # must not keep its last motion energy in the fusion.
        for b, p in self.procs.items():
            if b not in sample.links:
                p.stats.energy = 0.0
                p.stats.coherence = 0.0
                p.stats.reliable = False
        link_stats = {b: p.stats for b, p in self.procs.items()}
        fused, n_reliable = fuse_energy(link_stats)
        sec_e = sector_energies(link_stats, self.order, sectors=3)
        sec_idx, sec_conf = dominant_sector(sec_e)

        # CSI motion is the better detector where a link has it
        link_energy = {b: s.energy for b, s in link_stats.items()}
        csi_live = bool(csi_out and csi_out.get("live"))
        if csi_live and not calibrating:
            fused = max(fused, csi_out.get("energy", 0.0))
            for l in csi_out.get("links", []):
                link_energy[l["link"]] = max(link_energy.get(l["link"], 0.0), l["energy"])

        z, is_anom = self.anomaly.push(fused)
        state, transition = self.room.update(fused, now=sample.ts)
        occ_note = ""
        if csi_live and state == "EMPTY" and csi_out.get("presence", "").startswith("still"):
            state = "STILL"                       # display only: CSI sees a still person
            occ_note = csi_out["presence"]

        zmap = {}
        if self.mapper is not None:
            zmap = self.mapper.locate(link_energy)
            # name a zone only once calibrated and while the room reads as moving
            if calibrating or state in ("EMPTY", "STILL"):
                zmap["zone"], zmap["zone_conf"] = "", 0.0

        act = {}
        if self.activity is not None:
            live = {b: (self.procs[b].stats.clean, self.procs[b].stats.energy)
                    for b in sample.links if b in self.procs}
            act = self.activity.update(sample.ts, live, fused, calibrating, state)

        # build link view sorted by signal strength
        links_view = []
        for b in self.order:
            st = self.procs[b].stats
            links_view.append({
                "bssid": b,
                "ssid": st.ssid or "(hidden)",
                "rssi": round(st.last_rssi, 1),
                "clean": round(st.clean, 2),
                "baseline": round(st.baseline, 2),
                "residual": round(st.residual, 2),
                "rms": round(st.raw_energy, 3),
                "floor": round(st.floor, 3),
                "energy": round(st.energy, 3),
                "coherence": round(st.coherence, 3),
                "reliable": st.reliable,
                "stale": b not in sample.links,
            })
        links_view.sort(key=lambda d: d["rssi"], reverse=True)

        snap = Snapshot(
            ts=sample.ts,
            energy=round(fused, 4),
            z=round(z, 2),
            state=state,
            dwell=round(self.room.dwell, 1),
            n_links=len(sample.links),
            n_reliable=n_reliable,
            calibrating=calibrating,
            calib_remaining=max(0.0, self.calibrate_seconds -
                                (time.time() - self._t_start)),
            backend=self.backend.name,
            backend_desc=self.backend.description,
            unit=sample.unit,
            sector=_SECTOR_NAMES[sec_idx] if sec_idx >= 0 else "",
            sector_conf=round(sec_conf, 2),
            sectors=[round(x, 3) for x in sec_e],
            links=links_view,
            thresholds={"still": self.room.cfg.still_enter,
                        "motion": self.room.cfg.motion_enter,
                        "active": self.room.cfg.active_enter},
            ruview_note=self.snapshot.ruview_note,
            ruview_installed=self.snapshot.ruview_installed,
            csi=csi_out or {},
            occupancy_note=occ_note,
            **zmap,
            **act,
        )
        with self._lock:
            self.snapshot = snap
            listeners = list(self._listeners)

        if self.store:
            self.store.log_sample(sample.ts, fused, state, len(sample.links), z)
            if transition:
                self.store.log_event(sample.ts, "transition", transition)
            if zmap.get("zone") and zmap["zone"] != self._zone_prev:
                self.store.log_event(sample.ts, "zone", zmap["zone"])
            if is_anom:
                self.store.log_event(
                    sample.ts, "anomaly", f"z={z:.1f} energy={fused:.2f}")

        a = act.get("activity", "")
        if a and a != self._act_prev and a not in ("calibrating", "warming up"):
            if self.store:
                self.store.log_event(sample.ts, "activity", a)
            self._emit_event("activity", a, sample.ts)
        self._act_prev = a

        if zmap.get("zone") and zmap["zone"] != self._zone_prev:
            self._emit_event("zone", zmap["zone"], sample.ts)
        self._zone_prev = zmap.get("zone", "")

        if transition:
            self._emit_event("transition", transition, sample.ts)
        if is_anom:
            self._emit_event("anomaly", f"z={z:.1f}", sample.ts)

        payload = snap.to_dict()
        for fn in listeners:
            try:
                fn(payload)
            except Exception:
                pass

    def _no_data(self, now: float, calibrating: bool) -> None:
        """Nothing has arrived for a while: say so instead of freezing on the
        last snapshot (which could be ACTIVE forever)."""
        with self._lock:
            if self.snapshot.state == "NO DATA":
                return
            snap = Snapshot(
                ts=now, state="NO DATA", calibrating=calibrating,
                calib_remaining=max(0.0, self.calibrate_seconds - (now - self._t_start)),
                backend=self.backend.name, backend_desc=self.backend.description,
                thresholds=self.snapshot.thresholds,
                ruview_note=self.snapshot.ruview_note,
                ruview_installed=self.snapshot.ruview_installed)
            self.snapshot = snap
            listeners = list(self._listeners)
        if self.store:
            self.store.log_event(now, "transition", "no data")
        payload = snap.to_dict()
        for fn in listeners:
            try:
                fn(payload)
            except Exception:
                pass
        self._emit_event("transition", "no data", now)

    def _emit_event(self, kind: str, detail: str, ts: float) -> None:
        ev = {"_event": kind, "detail": detail, "ts": ts}
        with self._lock:
            listeners = list(self._listeners)
        for fn in listeners:
            try:
                fn(ev)
            except Exception:
                pass
