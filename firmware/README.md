# ESP32 nodes for RavenScope

`rssi_node/rssi_node.ino` makes an ESP32 report the signal strength of its link to the
hub router and, by default, the channel state (CSI) of every frame it hears from the router
and from the other nodes. RavenScope's `mqtt` backend turns each node into one link and runs
its normal pipeline on it; the CSI frames feed the CSI stage (through-wall motion, breathing,
posture) shown on `/vitals`.

> **Status: the CSI build runs on a CH340 ESP32 board** (esp32 core 4.0.0, PubSubClient 2.8;
> 74 % of flash, 15 % of RAM). Tested at home with one board against a home router: ~49 CSI
> frames/s through the serial bridge. Not yet run with two boards or in the lab.

**Traffic for the measurements.** The node pings the router 50 times a second and also sends it
50 ARP requests a second. Many home routers rate-limit ping replies to a few per second; ARP
replies are not limited and never leave the network. The ping timeout equals the ping interval,
because esp_ping waits for each reply before sending the next. Every 5 s the node prints
`# ping replies N, lost M`; a router that answers few pings is fine as long as the bridge shows
~40–60 CSI frames/s.

Build and flash one board per node name (serial reporting, CSI on):

    arduino-cli compile --fqbn esp32:esp32:esp32 \
      --build-property 'compiler.cpp.extra_flags=-DREPORT_SERIAL=1 -DNODE_NAME="w1"' firmware/rssi_node
    arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 firmware/rssi_node

Repeat with `-DNODE_NAME="w2"` for the second board.

**Testing away from the lab** (e.g. at home with one board): put your home 2.4 GHz network in
`rssi_node/secrets_home.h` (git ignores it, so the lab's `secrets.h` stays as it is) and add
`-DUSE_HOME_WIFI=1` to the flags. With one board you get one CSI link, `w1>hub`, to your home
router: walking between them should light up motion on `/vitals`, sitting still within a metre
or two of that line should give a breathing rate after ~20 s, and putting the router in the next
room tests through-wall motion. Run RavenScope without `--lab` (or with a lab file describing
your home) and calibrate with nobody near the link. Add `-DREPORT_CSI=0` for the old
RSSI-only behaviour (115200 baud, 20 pings/s).

Then forward both boards to the broker (the CSI build talks at **921600 baud**, the bridge
default):

    python tools/serial_bridge.py --port /dev/ttyUSB0 --port /dev/ttyUSB1

Every 5 s the bridge prints frames/s per CSI link; expect roughly 40–60 for `w1>hub` and for
the node-to-node links. If a board prints `# csi queue full`, the serial link is not keeping up.
Add `--record raw.log` to keep every raw line with a timestamp, so sessions can be re-analysed
offline.

For breathing, put a board **within about a metre of the person's chest**: at 2–4 m the effect
of a still person on a single link was too small in testing.

## 1. Broker

Any MQTT 3.1.1 broker works. With Mosquitto, a minimal `mosquitto.conf` for a trusted
lab network:

    listener 1883
    allow_anonymous true

For anything shared, set `allow_anonymous false` and give each node its own login.

## 2. Flash a node

1. Arduino IDE with the ESP32 board package and the **PubSubClient** library.
2. Edit the top of `rssi_node.ino`: SSID, password, broker address, and a unique `NODE_ID`
   (`w1` ... `w8`).
3. Board **ESP32 Dev Module**, upload.

## 3. Run RavenScope on the broker's readings

    pip install "raven-scope[mqtt]"
    raven-scope --backend mqtt --mqtt-host 192.168.1.10 --no-browser

Add `--lab lab.json` (copy `lab.example.json` and put in your room size, hub, node
positions and zones) to get the zone map at `http://localhost:8731/map`.

Open `http://localhost:8731/lab`. Each node appears as a link named `w1 -> hub`.
Stay still for the calibration period (`--calibrate`, default 30 s), then walk between
the node and the hub and watch the energy rise.

## Try it with no hardware

Publish a fake node from any machine with the Mosquitto clients installed:

    mosquitto_pub -h 192.168.1.10 -t lab/csi/w1/features -m '{"rssi":-52,"peer":"hub"}'

Repeat about 5 times a second. RavenScope needs readings at least as often as its own
sampling interval (0.4 s by default).

## Notes

- A node that stops publishing keeps reporting its last value for 6 seconds so its motion
  energy settles to zero, then is dropped.
- Readings are timestamped on arrival, because ESP32 clocks are not synchronised.
- RSSI has 1 dB resolution; CSI gives 52 subcarrier amplitudes per frame. CSI messages are
  ~240 bytes, so the sketch raises PubSubClient's buffer to 512 bytes for the MQTT build.
- For breathing and posture, calibrate with the room empty: everything is measured against the
  empty-room profile. Keep the nodes and the router where they are after training postures.
