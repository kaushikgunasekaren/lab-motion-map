# ESP32 nodes for RavenScope

`rssi_node/rssi_node.ino` makes an ESP32 report the signal strength of its link to the
hub router. RavenScope's `mqtt` backend turns each node into one link and runs its normal
pipeline on it.

> **Status: compiles, not yet flashed.** The Python side is tested against a real MQTT broker
> with a simulated node. The sketch builds for ESP32 Dev Module with arduino-cli (esp32 core
> 4.0.0, PubSubClient 2.8): 73 % of flash, 15 % of RAM. It has not run on a board.

    arduino-cli compile --fqbn esp32:esp32:esp32 firmware/rssi_node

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

- A node that stops publishing keeps reporting its last value for 12 seconds so its motion
  energy settles to zero, then is dropped.
- Readings are timestamped on arrival, because ESP32 clocks are not synchronised.
- RSSI has 1 dB resolution. CSI amplitude, added later, should give finer detail.
