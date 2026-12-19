"""Forward USB-connected nodes' readings to MQTT.

For nodes flashed with REPORT_SERIAL 1: each prints lines like

    w1 {"rssi":-51,"peer":"hub"}

on USB serial. This publishes each one to lab/csi/<node>/features, exactly
what the node would publish itself over Wi-Fi. Lines whose JSON has a "csi"
key are CSI frames and go to lab/csi/<node>/csi instead. Lines starting with
'#' are status messages and are echoed to the terminal.

    python tools/serial_bridge.py --port /dev/ttyUSB0 --port /dev/ttyUSB1

The CSI firmware talks at 921600 baud (the default here); use --baud 115200
for boards flashed with REPORT_CSI 0.

Each port gets its own reader thread. A board that is unplugged or resets is
reopened every 2 seconds until it comes back. Needs pyserial and paho-mqtt.
"""
import argparse
import json
import sys
import threading
import time

import paho.mqtt.client as mqtt
import serial


MACS = {}          # "m:a1b2c3" -> node name, learned from "# mac w1 m:a1b2c3" lines


def route(line, all_peers=False):
    """Decide what to do with one serial line.

    Returns ("status", text), ("mac", None), (None, None) to drop it, or
    ("features"|"csi", node, body, data) to publish body on
    <prefix>/<node>/<kind>."""
    if line.startswith("#"):
        parts = line[1:].split()
        if len(parts) == 3 and parts[0] == "mac" and parts[2].startswith("m:"):
            if MACS.get(parts[2]) != parts[1]:
                MACS[parts[2]] = parts[1]
                print(f"bridge: {parts[2]} is node {parts[1]}", flush=True)
            return ("mac", None)
        return ("status", line[1:].strip())
    node, _, body = line.partition(" ")
    try:
        data = json.loads(body)
    except ValueError:
        return (None, None)                   # boot noise
    if not node.isidentifier() or not isinstance(data, dict):
        return (None, None)
    peer = str(data.get("peer", "hub"))
    if peer.startswith("m:"):
        if peer in MACS:
            data["peer"] = MACS[peer]          # node-to-node link
            body = json.dumps(data, separators=(",", ":"))
        elif not all_peers:
            return (None, None)                # some other device on the channel
    kind = "csi" if "csi" in data else "features"
    return (kind, node, body, data)


def reader(port, baud, client, prefix, counts, lock, all_peers=False, rec=None):
    while True:
        try:
            ser = serial.Serial(port, baud, timeout=1)
            print(f"bridge: opened {port}", flush=True)
        except (serial.SerialException, OSError) as e:
            print(f"bridge: {port} not available ({e}); retrying", flush=True)
            time.sleep(2)
            continue
        try:
            while True:
                line = ser.readline().decode("utf-8", "replace").strip()
                if not line:
                    continue
                if rec is not None:
                    with lock:
                        rec.write(f"{time.time():.3f} {line}\n")
                r = route(line, all_peers)
                if r[0] == "status":
                    print(f"{port}:", r[1], flush=True)
                    continue
                if r[0] not in ("features", "csi"):
                    continue
                kind, node, body, data = r
                client.publish(f"{prefix}/{node}/{kind}", body)
                key = f"{node}>{data.get('peer', 'hub')}" + (" csi" if kind == "csi" else "")
                with lock:
                    c = counts.setdefault(key, [0, None])
                    c[0] += 1
                    c[1] = data.get("rssi")
        except (serial.SerialException, OSError) as e:
            print(f"bridge: lost {port} ({e}); reopening", flush=True)
            try:
                ser.close()
            except Exception:
                pass
            time.sleep(2)


def main(argv=None):
    p = argparse.ArgumentParser(description="Forward USB nodes' readings to MQTT")
    p.add_argument("--port", action="append",
                   help="serial port; repeat for several nodes (default /dev/ttyUSB0)")
    p.add_argument("--baud", type=int, default=921600,
                   help="serial speed: 921600 for the CSI firmware (default), "
                        "115200 for REPORT_CSI 0 builds")
    p.add_argument("--mqtt-host", default="127.0.0.1")
    p.add_argument("--mqtt-port", type=int, default=1883)
    p.add_argument("--prefix", default="lab/csi")
    p.add_argument("--record", metavar="FILE",
                   help="also append every raw serial line, with a receive timestamp, to FILE "
                        "(for re-analysing CSI offline)")
    p.add_argument("--all-peers", action="store_true",
                   help="also forward links to transmitters that are not nodes")
    a = p.parse_args(argv)
    ports = a.port or ["/dev/ttyUSB0"]

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        client = mqtt.Client()
    client.connect(a.mqtt_host, a.mqtt_port, keepalive=30)
    client.loop_start()

    counts, lock = {}, threading.Lock()
    rec = open(a.record, "a", buffering=1, encoding="utf-8") if a.record else None
    for port in ports:
        threading.Thread(target=reader, daemon=True,
                         args=(port, a.baud, client, a.prefix, counts, lock, a.all_peers, rec)).start()
    print(f"bridge: {', '.join(ports)} @ {a.baud} -> mqtt://{a.mqtt_host}:{a.mqtt_port}/"
          f"{a.prefix}/<node>/features and .../csi", flush=True)
    try:
        while True:
            time.sleep(5)
            with lock:
                summary = ", ".join(
                    (f"{n}: {c[0] / 5:.0f} frames/s" if n.endswith(" csi")
                     else f"{n}: {c[0]} readings, rssi {c[1]}")
                    for n, c in sorted(counts.items())) or "no readings"
                for c in counts.values():
                    c[0] = 0
            print(f"bridge (5 s): {summary}", flush=True)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
