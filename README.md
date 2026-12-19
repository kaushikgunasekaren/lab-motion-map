# Lab motion map

A passive motion map for a lab: ESP32 boards around a room report Wi-Fi signal strength over MQTT, and the signal processing, room state and dashboard come from [RavenScope](https://github.com/tmanish/raven-scope) (MIT). Nobody carries or wears anything.

This repo starts from RavenScope and adds:

- **`mqtt` capture backend** (`ravenscope/capture/mqtt.py`): each ESP32 node becomes one RavenScope link. Run with `raven-scope --backend mqtt --mqtt-host <broker>`.
- **ESP32 node sketch** (`firmware/`): publishes a node's link signal strength 5 times a second. Compiles for ESP32 Dev Module (arduino-cli, esp32 core 4.0.0, PubSubClient 2.8); **not yet flashed on real hardware.**
- **`/lab` explainer page**: an interactive walk-through of multipath physics and of each processing stage, fed by your live signal. The engine now exposes the intermediate stages for it.
- **Lab model and zone map** (`ravenscope/labmodel.py`, `lab.example.json`, `/map`): a JSON file gives the room size, hub, node positions and named zones. Each link's motion energy is spread over the floor near the straight line between its node and the hub (radio tomographic imaging weighting), and each zone gets the mean of that heat. The hottest zone is named while the room reads MOTION or ACTIVE. Run with `--lab lab.json`; the page is at `/map`, the geometry at `/api/lab`, and the snapshot gains `zone`, `zones`, `heat` and `peak`.
- **`labsim` backend**: a virtual walker tours the zones of a lab model and shadows the links it crosses, with 1 dB steps like the ESP32. Try it with `raven-scope --backend labsim --lab lab.example.json`. It is a simulator, and the page says so.
- **CSI tier** (`ravenscope/csi.py`, `/vitals`): the node sketch now also streams the channel state (52 subcarrier amplitudes) of every frame it hears from the router and the other nodes, about 50 frames/s per link. On top of it: **motion that works through walls** (links that cross a wall drawn in the lab model's `"walls"` are labelled through-wall), **static presence** (a still person changes each link's profile against the empty room), **breathing rate** for a still person near a link, and **posture classification** you train on your room (standing / sitting / lying / empty). CSI motion also feeds the room state and the zone map. The `labsim` backend simulates CSI too, so the page can be tried without boards. Details and limits are in [the CSI section](#csi-tier-through-walls-breathing-posture).
- **Lab model from a USD scan** (`tools/usd_to_lab.py`): turns a lidar scan of the room (e.g. the robot dog's `lab_env.usda`: a 0.1 m voxel mesh named `obstacles`) into a lab model. It straightens the room (the dominant wall angle is rotated away), fits the outline as walls, turns furniture clusters into zones (`Area 1`, `Area 2`, … from the largest; rename them), and keeps a coarse floor plan that `/map` draws under the heat map. The router and boards aren't in a scan: pass their positions in the scan's coordinates, or add prims named `hub`, `w1`, `w2`, … to the USD.

      python tools/usd_to_lab.py ~/Downloads/lab_env.usda -o lab.scan.json --png lab.scan.png \
          --hub X,Y --node w1=X,Y --node w2=X,Y
      python -m ravenscope --backend mqtt --lab lab.scan.json

  A board placed outside the fitted walls (in a corridor, say) gets through-wall links. Add partitions the scan missed with `--wall X0,Y0,X1,Y1`. On `lab_env.usda` it finds a 17.4 m x 26.6 m room rotated 5.25° and 12 furniture zones.

  **The lab's map is in the repo** as [`lab.scan.json`](lab.scan.json) (preview: [`docs/lab-scan.png`](docs/lab-scan.png)). It is *layout-only* (`--layout-only`): floor plan, walls and zones, but no router or board positions yet, so `/map` shows the room without links. Regenerate it with `--hub` / `--node` once the boards are mounted.
- **Unit tests** (`tests/`): `python -m unittest discover tests`.

- **ROS 2 bridge** (`ravenscope/ros_bridge.py`, `ros/`): publishes the sensing as ROS 2 topics and a motion-cost layer for Nav2; see [ROS 2](#ros-2-topics-and-a-nav2-costmap-layer).
- **MCP server** (`ravenscope/mcp_server.py`): read-only tools so Claude or any MCP client can ask what the lab is doing; see [MCP server](#mcp-server-ask-claude-about-the-lab).
- **Fewer false alarms on fixed nodes**: the RSSI noise floor skips the first window, uses the 95th percentile with a 15 % margin, and never goes below 0.6 dB for MQTT nodes (integer-dB RSSI flickers by 1 dB in an empty room).

Planned, not built yet: a tracker (smoothing the zone over time), `lab/map/#` publishing, and a way to draw the lab model in the browser instead of editing JSON.

**Honest limits.** Passive sensing shows where motion is, not who it is. Expect one trackable walker at about 1.5 m error and blurring of several people. With RSSI alone a still person is mostly missed; with CSI nodes a still person near a link shows up as a profile change, and their breathing once they have kept still for about 20 s. It senses people who have not opted in, so tell everyone who works in the lab that it is running.

Tested so far: the backend against a real MQTT broker with simulated nodes (links appear by node name, motion raises the state to ACTIVE, and it settles afterwards). With a short 10-second calibration and 1 dB RSSI steps, the noise floor was underestimated and caused some false MOTION in quiet periods; use the default 30-second calibration.

Zone map, in the simulator only (example lab, 6 nodes, 8 seeds): while the walker is moving inside a zone, a zone is named 82 % of the time and it is the right one 72 % of the time. After the walker leaves, RavenScope's room state can stay ACTIVE for up to about 20 s (the slow baseline absorbs the walker's shadowing, and the return to normal reads as motion), and a zone stays named during that time. Real-hardware numbers will differ.

## CSI tier: through walls, breathing, posture

The classic ESP32 (ESP-WROOM-32) reports Channel State Information for every frame it receives: amplitude and phase on the 52 data subcarriers of a 20 MHz channel. RSSI collapses that into one number in 1 dB steps; CSI keeps the shape of the multipath, which a body changes long before it moves the total power by a dB.

**Data path.** Each node enables CSI on the legacy long training field and pings the router 50 times a second. For every frame from the router, or from another node (same vendor prefix), it sends `{"csi":"<base64 of 128 bytes>","peer":"hub","rssi":-48,"t":<µs>}`, at most one frame per 15 ms per transmitter. Over serial that is ~25 kB/s per node, so the CSI build runs at 921600 baud; `tools/serial_bridge.py` routes those lines to `lab/csi/<node>/csi` and the `mqtt` backend queues them for the engine. The radio's microsecond timestamp is used for timing, so bursts from serial or MQTT don't smear the signal.

**Processing** (`ravenscope/csi.py`, stdlib only). Frames are binned at 10 Hz per link and each bin is divided by its mean, which cancels automatic gain changes.

| Output | How |
|---|---|
| Motion | Mean over subcarriers of each subcarrier's spread over the last second, against the link's quiet level from calibration. Joins the room state and the zone map (max of RSSI and CSI per link). |
| Through-wall | Same detector; a link whose node-to-hub line crosses a `"walls"` segment in the lab model is labelled through-wall on `/vitals` and drawn on `/map`. |
| Still presence | RMS change of the last 3 s profile (13 groups of 4 subcarriers) from the empty-room profile, above 3× its empty-room wobble. A room the RSSI tier calls EMPTY is shown as STILL. |
| Breathing | Each subcarrier band-passed to 0.15–0.6 Hz (9–36 breaths/min) as it arrives; once a second the six strongest (skipping subcarriers −4…+4 next to the channel centre, which wobble at ~0.5 Hz on real boards) are sign-aligned and averaged, and a Hann-windowed spectrum of the still stretch (20–30 s, restarted after any movement) gives the rate. Reported only with one clear peak (≥ 30 % of band power) and in-band power ≥ 3× the empty-room level, both over the window and the last 10 s. |
| Posture | k-NN (k = 5) on the profile change per link, recorded on `/vitals` while the person is still; needs ≥ 8 examples of two postures; saved to `posture_model.json`. |

**Calibrate with the room empty.** Presence, breathing and posture are all measured against the empty-room profile learned during calibration.

**First real-hardware test** (one ESP32-WROOM-32 at home, link to the home router, 2026-12-18):

- CSI reached the host at ~49 frames/s, after two firmware fixes found in the test: a long ping timeout stalled the stream on every lost reply, and the router answered only ~2 pings/s, so the node now also sends ARP requests to it (from 11 to ~49 frames/s).
- Walking across the link was detected every time.
- Calibration with movement in it spoiled every threshold in the first run; calibration now ignores moving bins and reports `cal_disturbed`.
- With the board 2–4 m away, a person sitting on the link changed the profile only ~2× the empty-room wobble (below the 3× presence threshold) and no breathing rhythm rose above the empty room. With the board **0.5–1 m in front of the chest**, presence was clear (~9×) and several subcarriers peaked at 18.0–18.6/min against a counted **18 breaths/min**. The detector then reported 13.8–19.8/min (mostly ~15) on the recording: it now picks subcarriers by rhythm clarity and only restarts on big movements, but it is not accurate yet and needs more recordings. Subcarriers −4…+4 carry a ~0.5 Hz wobble even in an empty room and are left out.

**Simulator results** (`labsim`, desk layout, 2 links; real rooms will be noisier): breathing at 10, 15, 24 and 30 breaths/min read within 0.3/min once the walker had been still for ~20 s, with none reported in the empty room or after leaving; a still walker read as present about 98 % of the time; posture trained on one tour and tested on the next was right 98 % of the time. (Real-board results are above.)

Try it without boards:

    python -m ravenscope --backend labsim --lab lab.desk.json      # then open /vitals

---

# RavenScope

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: light)" srcset="docs/social-card-light.png">
    <source media="(prefers-color-scheme: dark)" srcset="docs/social-card-dark.png">
    <img src="docs/social-card-dark.png" alt="RavenScope — WiFi motion radar" width="100%">
  </picture>
</p>

<p align="center">
  <img alt="Python 3.8+" src="https://img.shields.io/badge/python-3.8%2B-3776AB?logo=python&logoColor=white">
  <img alt="Dependencies: none" src="https://img.shields.io/badge/dependencies-none-2fe3cf">
  <img alt="Platforms" src="https://img.shields.io/badge/platforms-macOS%20%7C%20Linux%20%7C%20Windows-8a7dff">
  <img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-22c55e">
</p>

> **Turn the WiFi you already have into a live motion, presence & through-wall radar — zero extra hardware, zero pip dependencies.**

RavenScope watches the signal strength (RSSI) of the access points around a laptop and the tiny fluctuations a moving body imprints on those radio waves. A person moving through the space changes the multipath environment between the laptop and every nearby router or repeater; RavenScope's DSP pipeline pulls that signal out of the noise and turns it into a live readout of an empty / still / moving / active room, a coarse left-center-right direction estimate, and an anomaly alarm — all rendered on a frosted-glass dashboard in the browser.

Because WiFi travels through interior walls, a body in the radio path registers even when it isn't in line of sight — so RavenScope picks up **coarse motion on the other side of an interior wall**, off the routers already in the building. That's the genuinely surprising part, and it's real. The capability section below explains exactly how far it goes, and where it stops.

It runs entirely on commodity hardware using only the Python standard library, and it's built to be forked and extended.

**See it running** — detecting movement, then escalating to continuous activity. macOS, built-in WiFi, a single live access point, no extra hardware:

![RavenScope detecting motion](docs/dashboard-motion.png)

![RavenScope escalating to continuous activity](docs/dashboard-active.png)

## Quick start

Requires Python 3.8+ and nothing else — no `pip install`, no compiler, no downloads.

```bash
git clone https://github.com/tmanish/raven-scope.git
cd raven-scope
python3 -m ravenscope
```

The dashboard opens at **http://localhost:8731**. To preview it on a machine with no WiFi (a physics simulator, not real sensing):

```bash
python3 -m ravenscope --simulate
```

## What it can and cannot do — honestly

RavenScope uses **commodity WiFi RSSI**, which is what's available with no extra hardware. RSSI is coarse. Here is the truthful capability table:

| Capability | Status | Notes |
|---|---|---|
| Presence (room empty vs occupied) | ✅ Live | RSSI variance rises when a body perturbs multipath |
| Motion energy (how much movement) | ✅ Live | Windowed RMS of detrended RSSI across all links |
| Activity level (still / moving / active) | ✅ Live | Hysteretic state machine over fused motion energy |
| Coarse through-wall motion | ✅ Live\* | WiFi passes through interior walls; a body in the path still shows up |
| Coarse direction (left / center / right) | ✅ Live\* | Needs several visible APs; meaningless on a single-AP link |
| Anomaly alarm (sudden change) | ✅ Live | Robust z-score with debounce + cooldown |
| Breathing rate | ✅ With CSI nodes | Still person within a couple of metres of a link line; see [CSI tier](#csi-tier-through-walls-breathing-posture) |
| Still-person presence | ✅ With CSI nodes | Profile change against the empty room (moved furniture triggers it too) |
| Through-wall motion | ✅ With CSI nodes | Far more sensitive than RSSI; links crossing a lab-model wall are labelled |
| Posture (standing / sitting / lying) | ✅ With CSI nodes, trained | k-NN on profile changes you record in your room; retrain if the room changes |
| Heart rate | 🔒 Locked | Needs cleaner phase than a single-antenna ESP32 gives |
| Pose / skeleton (keypoints) | 🔒 Locked | Needs multi-antenna research NICs and camera-labelled training data |
| Through-wall *imaging* / counting / ID | 🔒 Locked | Not possible with a few single-antenna links |

**\* About the through-wall and direction rows.** What RavenScope detects is *coarse motion and presence* — "something moved," not "who, where, or how many." Reliability swings a lot with the environment: a body near the laptop↔AP path through a thin interior wall registers well; thick walls, distance, or movement that doesn't sit between the laptop and an access point fade into the noise fast. The strongest, most reliable case is movement that obstructs the line between the laptop and a router. Treat it as a coarse presence/motion sensor that happens to see through interior walls — not a through-wall camera.

The locked rows are **physically impossible from RSSI alone** — no software can recover them without channel-state information (CSI). RavenScope is honest about this in the UI rather than synthesizing a fake heartbeat. Attaching a ~$9 ESP32-S3 CSI source and installing the optional `ruview` extra lets RavenScope detect the CSI core and report that the tier is available (see [Extending RavenScope](#extending-ravenscope)).

## Usage

```bash
# Auto-detect the WiFi backend, calibrate, open the dashboard
python3 -m ravenscope

# Preview with the built-in physics simulator (no radio needed)
python3 -m ravenscope --simulate

# Headless / server box: don't open a browser, just serve
python3 -m ravenscope --headless --host 0.0.0.0 --port 8731

# Pick a backend explicitly
python3 -m ravenscope --backend linux       # nmcli / iw       (best multi-AP)
python3 -m ravenscope --backend windows      # netsh wlan       (good multi-AP)
python3 -m ravenscope --backend macos        # airport / wdutil / system_profiler
python3 -m ravenscope --backend ping         # universal fallback (gateway RTT jitter)

# Longer baseline calibration (default 30s)
python3 -m ravenscope --calibrate 45
```

It can also be installed as a console command with `pip install -e .`, after which `raven-scope` runs it directly.

### Calibration matters

For the first ~30 seconds RavenScope learns the room's *quiet* baseline. **Stay still or step out of the room during calibration.** A clean baseline is the difference between a crisp empty/occupied readout and a jumpy one — in testing, a clean calibration gave roughly a 5× separation between "quiet room" and "person moving" energy. If detection feels insensitive to gentle movement, recalibrate carefully, then consider lowering `StateConfig.motion_enter` in `state.py` (more sensitivity, more false triggers).

### A VPN can suppress detection

If RavenScope reads a signal but barely reacts to movement, **check whether a VPN is active** — it's a known confounder. A VPN doesn't touch the WiFi radio (so RSSI still reads), but it routes all IP traffic into a tunnel and adds a virtual interface (`utun` on macOS, `tun`/`tap` on Linux). That hurts sensing two ways: the `ping` backend's gateway round-trip now travels through the tunnel to a remote endpoint, so the local multipath jitter that encodes motion gets smoothed out; and the virtual interface can change which interface the OS reports as primary, leaving the reader with stale or empty data. Disabling the VPN restores normal behavior. (Observed on macOS: VPN on → muted/single-link; VPN off → full motion + neighbor signals.)

## How it works

```
WiFi RSSI (per access point)
   → Hampel despike (kill beacon-jitter outliers)
   → EMA baseline + detrend (remove slow drift, keep the wobble a body makes)
   → windowed RMS  → per-link motion energy
   → coherence gate (trust links that agree)
   → multi-AP trimmed fusion  → room motion energy + L/C/R sectors
   → hysteretic state machine  → EMPTY / STILL / MOTION / ACTIVE
   → robust z-score  → anomaly alarm
   → SQLite log + Server-Sent-Events → live browser dashboard
```

Every neighboring router or repeater is treated as a free radar illuminator: the more access points the laptop can see, the better the sectoring and the more robust the presence detection. RavenScope prefers backends that report **all** visible BSSIDs (`nmcli`, `netsh ... mode=bssid`) over ones that only see the connected AP.

### Per-OS notes

- **Linux** — `nmcli` for multi-AP scans, falls back to `iw`. Best multi-AP support.
- **Windows** — `netsh wlan show interfaces` plus `show networks mode=bssid`. Good multi-AP support.
- **macOS** — Apple removed the old `airport` tool and now **redacts the network name (SSID)** from `wdutil`/`system_profiler` unless the process has Location Services permission. RSSI still flows, so sensing works; if the SSID shows blank, grant the terminal app Location access, otherwise RavenScope shows the network as hidden. The no-sudo `system_profiler` path also parses the **"Other Local Wi-Fi Networks"** list, so several illuminators (connected AP + visible neighbours) are available without sudo and direction becomes meaningful — but those neighbour readings come from the periodic scan (slow to refresh), so the connected AP still does most of the live motion work. `--backend ping` remains a reliable universal alternative.
- **Anything** — `--backend ping` measures gateway round-trip-time jitter as a motion proxy. Lower fidelity, but works everywhere with no privileges.

## Lab: learn how it works, live

Open **http://localhost:8731/lab** while RavenScope is running. It's an interactive explainer in two parts:

1. **Multipath physics toy** — drag a router, laptop and person around a simulated room and watch the interference pattern, the received-signal trace, and the phasor sum change. Shows *why* a moving body perturbs WiFi.
2. **Live pipeline** — your real WiFi, one DSP stage per chart: raw RSSI → Hampel despike → baseline → residual → motion energy vs. calibrated noise floor → room state, with the formula and live numbers for each stage.

The page is a single static file (`ravenscope/web/lab.html`) fed by the same `/api/stream` the dashboard uses; the engine exposes the intermediate DSP values (`clean`, `baseline`, `residual`, `rms`, `floor`) on each link for it.

## Dashboard

A single self-contained HTML page in an Apple-style frosted-glass idiom: translucent panels floating over an ambient aurora field, a live motion-energy waterfall, a circular "illuminator scope" showing each access point as a glowing blip with a radar sweep, per-AP signal sparkbars, a room-state panel, a left/center/right sector meter, an event log, a 24-hour occupancy heatmap, and capability chips showing which tiers are live vs locked. It consumes a live Server-Sent-Events stream, updates in real time with no polling, uses the system font stack (no web-font fetch), and respects `prefers-reduced-motion`.

## Extending RavenScope

RavenScope is built to be forked and extended. Two clean seams:

**Add a new radio or platform** — implement the `CaptureBackend` interface in `ravenscope/capture/base.py`. A backend's only job is to return a `Sample` (a `bssid → RSSI` dict, optionally with SSIDs and the primary BSSID) each time `read()` is called; the engine handles timing, DSP, fusion, and state. Register it in `ravenscope/capture/__init__.py`. Use `linux.py` / `windows.py` / `ping.py` as templates.

**Wire in a real CSI source to unlock the locked tiers** — `ravenscope/capture/ruview_csi.py` probes for the RuView / `wifi-densepose` core and reports whether the CSI extractors are importable. Attaching an ESP32-S3 (or other CSI hardware) and feeding its Channel State Information into those extractors makes the breathing / heart-rate / pose / through-wall-imaging capabilities physically possible. RavenScope never fakes them from RSSI; it lights them up only when a genuine CSI stream exists.

Other good places to tinker: thresholds and hysteresis in `state.py`, the despike/detrend/energy DSP in `dsp.py`, and the multi-AP fusion + sectoring in `fusion.py`.

## Privacy

Everything runs locally. RavenScope never sends data anywhere. The optional SQLite log lives in a file the user controls (`--db PATH`, or `--no-store` to disable it). It records only signal statistics and state — never packet contents, never who is connected. No camera, no microphone, no wearable.

## Credits & acknowledgments

RavenScope was inspired by, and implements the RSSI sensing tier described in, the [**RuView**](https://github.com/ruvnet/ruview) WiFi-sensing project by [@ruvnet](https://github.com/ruvnet). RuView articulates the "any WiFi / no hardware" tier (coarse RSSI-based presence and motion) alongside its CSI-based tiers, and the idea of treating neighboring routers as free radar illuminators comes from that work.

For precision about what this repository contains: RavenScope's DSP pipeline, state machine, fusion, server, and dashboard are an **independent, from-scratch implementation using only the Python standard library** — no RuView source code is vendored or copied here. The only point of contact is the optional `ruview_csi.py` probe, which *imports* the `ruview` / `wifi-densepose` package **only if it has been installed separately**, to detect a CSI core; that package is not a dependency and is not bundled. Work that builds on the CSI tier via RuView should credit and follow the license of the RuView project for that portion.

## License

MIT — see [LICENSE](LICENSE).

## Zone mapping (passive plan)

Describe the room once in a lab file, then run:

    raven-scope --backend mqtt --mqtt-host <broker> --lab examples/lab.json

Two file styles are accepted. `lab.example.json` / `lab.desk.json` / the output of `tools/usd_to_lab.py` use named rectangular zones, a `hub` and optional `walls` and `floorplan`. `examples/lab.json` uses the compact style: nodes as `[x, y]` with the router as a node named `hub`, a zone grid (`{"size": 2, "blocked": [...]}`, named A1, A2, …), plus `doors`, `noisy_zones` (zone → discount 0..1 for fans or robots that move on their own) and `fresnel_width` (how wide a band around each link counts, in metres of excess path). YAML works too with PyYAML.

Each link votes for the floor near the line between its two radios; the snapshot gains `zone`, `zone_conf` and `zones`, and `/map` draws the heat. This is a coarse zone-level cue (never identity), and it is only as good as the node positions you enter. (`ravenscope/lab.py` keeps the original compact zone-voting API, `zone_energies()` / `top_zone()`, for scripts.)

## MCP server (ask Claude about the lab)

    pip install -e ".[mcp]"
    raven-scope-mcp --url http://127.0.0.1:8731      # stdio transport

Read-only tools: `get_room_state`, `get_zone_activity`, `get_node_health`, `get_vitals` (CSI nodes: still-person presence, breathing rate, through-wall motion, trained posture class) and `get_recent_events`. Add it to an MCP client as a stdio server running that command. It reports where motion is and whether the room looks occupied; it does not identify or count people.

## ROS 2: topics and a Nav2 costmap layer

`ravenscope/ros_bridge.py` follows a running RavenScope over HTTP (`/api/lab`, `/api/stream`) and republishes it with standard ROS 2 messages; RavenScope itself stays stdlib-only. rclpy comes from a ROS 2 install, not pip, and the project's `.venv` cannot import it, so the bridge runs with the system Python:

    python -m ravenscope --backend mqtt --lab lab.scan.json        # the sensor side, as usual
    ros/run_bridge.sh --url http://127.0.0.1:8731                  # sources /opt/ros/lyrical

| Topic (`/lab_motion/…`) | Type | Content |
|---|---|---|
| `state`, `zone`, `presence`, `posture` | std_msgs/String (latched) | room state, hottest zone, CSI presence, trained posture |
| `occupied` | std_msgs/Bool (latched) | moving, or a still person seen by the CSI tier |
| `motion_energy`, `breathing_rate` | std_msgs/Float32 | 0..1; breaths/min (NaN when not read) |
| `snapshot` | std_msgs/String | the full snapshot as JSON |
| `activity_grid` (+ `_updates`) | nav_msgs/OccupancyGrid, map_msgs/OccupancyGridUpdate | motion heat as cost 0..100 in the map frame |
| `lab_map` | nav_msgs/OccupancyGrid (latched) | scanned floor plan and walls |
| `markers` | visualization_msgs/MarkerArray | walls, zones, router, boards, links |
| `/diagnostics`, `/tf_static` | | room, zones, links, CSI calibration; `map → lab_motion` |

**Frames.** With `--align auto` and a lab file from `tools/usd_to_lab.py`, the map frame is the scan's own frame, so the grids sit on the scanning robot's map: on `lab.scan.json`, 97 % of the scan's obstacle voxels land on occupied `lab_map` cells (the rest within one cell). For other lab files, place the lab with `--align X,Y,YAW`.

**Nav2.** Add `ros/nav2_activity_layer.yaml` to the costmap params: one more `StaticLayer` on `/lab_motion/activity_grid` with `subscribe_to_updates`, plus two settings that are costmap-wide in Nav2: `use_maximum: true` (otherwise the layer overwrites and erases the map's walls where nothing moves) and `trinary_costmap: false` (otherwise every cost below 100 counts as free). Cost appears only once RavenScope is calibrated and the room reads MOTION/ACTIVE, and fades over `--hold` seconds (default 5). Tested with `nav2_costmap_2d` from the pixi workspace (`~/ros_ws`, robostack lyrical) talking to the system-ROS bridge (`RMW_IMPLEMENTATION=rmw_fastrtps_cpp` on both): on the simulated example lab the costmap kept all wall cells lethal in every sample and gained up to ~720 activity cells while the walker moved, back to zero a few seconds after. Not yet tested on a robot or in a rolling local costmap.

**RViz.** `rviz2 -d ros/lab_motion.rviz` shows the lab map, the activity grid as a costmap overlay, the markers and TF.

Limits: zone-level (about 1.5 m) and only as good as the board positions in the lab file. `lab.scan.json` is layout-only for now, so `activity_grid` stays empty until the router and boards are placed (`lab_map` and the other topics still publish). It reports where motion is; it never identifies or counts people.
