#!/usr/bin/env python3
"""Joystick to Esp-Fc SITL bridge, sends RcPacket (see lib/Hal/include/Hal/Sitl/Protocol.hpp) over UDP."""

import argparse
import selectors
import socket
import struct
import sys
import time

import evdev
from evdev import ecodes

PACKET = struct.Struct("<d16H")  # timestamp, 16 channels in us
CHANNELS = 16
AETR = {"roll": 0, "pitch": 1, "throttle": 2, "yaw": 3}
DEFAULT_MAP = "roll=ABS_RX,pitch=-ABS_RY,throttle=-ABS_Y,yaw=ABS_X"
DEFAULT_AUX = "aux1=BTN_SOUTH,aux2=BTN_EAST,aux3=BTN_WEST,aux4=BTN_NORTH"
DEADZONE = 0.03


def normalize(value, lo, hi, invert=False, deadzone=0.0):
    """Map raw axis value to 1000..2000 us."""
    if hi == lo:
        return 1500
    x = 2.0 * (value - lo) / (hi - lo) - 1.0
    if abs(x) < deadzone:
        x = 0.0
    x = max(-1.0, min(1.0, -x if invert else x))
    return int(round(1500 + 500 * x))


def parse_map(text):
    result = {}
    for item in filter(None, text.split(",")):
        name, code = item.split("=")
        invert = code.startswith("-")
        result[name.strip()] = (code.lstrip("-").strip(), invert)
    return result


def parse_aux(text):
    result = {}
    for item in filter(None, text.split(",")):
        name, code = item.split("=")
        result[int(name.strip().removeprefix("aux")) - 1] = code.strip()
    return result


def build_packet(timestamp, channels):
    return PACKET.pack(timestamp, *channels)


def find_devices():
    devices = []
    for path in evdev.list_devices():
        dev = evdev.InputDevice(path)
        axes = dev.capabilities().get(ecodes.EV_ABS, [])
        if len(axes) >= 4:
            devices.append(dev)
        else:
            dev.close()
    return devices


def list_devices():
    for dev in find_devices():
        print(f"{dev.path}  {dev.name}")
        for code, info in dev.capabilities().get(ecodes.EV_ABS, []):
            print(f"    {ecodes.ABS.get(code, code)}: {info.min}..{info.max}")


def pick_device(path, name):
    if path:
        return evdev.InputDevice(path)
    for dev in find_devices():
        if not name or name.lower() in dev.name.lower():
            return dev
    sys.exit("no joystick found, use --list")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--list", action="store_true", help="list joysticks and axes")
    ap.add_argument("--device", help="evdev path, e.g. /dev/input/event5")
    ap.add_argument("--name", help="select joystick by name substring")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9004)
    ap.add_argument("--rate", type=int, default=100, help="packets per second")
    ap.add_argument("--map", default=DEFAULT_MAP, help="axes, prefix code with '-' to invert")
    ap.add_argument("--aux", default=DEFAULT_AUX, help="toggle buttons for aux channels")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    if args.list:
        list_devices()
        return

    dev = pick_device(args.device, args.name)
    axes_cfg = parse_map(args.map)
    aux_cfg = parse_aux(args.aux)
    abs_info = {ecodes.ABS.get(c, c): i for c, i in dev.capabilities().get(ecodes.EV_ABS, [])}
    for name, (code, _) in axes_cfg.items():
        if name not in AETR or code not in abs_info:
            sys.exit(f"bad axis mapping {name}={code}, use --list")

    channels = [1500] * CHANNELS
    channels[AETR["throttle"]] = 1000
    for i in range(4, CHANNELS):
        channels[i] = 1000
    values = {code: info.value for code, info in abs_info.items()}

    def update_axis(code_name):
        for name, (code, invert) in axes_cfg.items():
            if code == code_name:
                info = abs_info[code]
                dz = 0.0 if name == "throttle" else DEADZONE
                channels[AETR[name]] = normalize(values[code], info.min, info.max, invert, dz)

    for code_name in abs_info:
        update_axis(code_name)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sel = selectors.DefaultSelector()
    sel.register(dev, selectors.EVENT_READ)
    period = 1.0 / args.rate
    next_send = time.monotonic()
    print(f"{dev.name} ({dev.path}) -> {args.host}:{args.port}", file=sys.stderr)

    try:
        while True:
            timeout = max(0.0, next_send - time.monotonic())
            if sel.select(timeout):
                for ev in dev.read():
                    if ev.type == ecodes.EV_ABS:
                        name = ecodes.ABS.get(ev.code, ev.code)
                        if name in abs_info:
                            values[name] = ev.value
                            update_axis(name)
                    elif ev.type == ecodes.EV_KEY and ev.value == 1:
                        for aux, btn in aux_cfg.items():
                            if ecodes.BTN.get(ev.code, ecodes.KEY.get(ev.code)) == btn:
                                ch = 4 + aux
                                channels[ch] = 2000 if channels[ch] < 1500 else 1000
            now = time.monotonic()
            if now >= next_send:
                sock.sendto(build_packet(now, channels), (args.host, args.port))
                next_send += period
                if next_send < now:
                    next_send = now + period
                if args.verbose:
                    print(" ".join(f"{c:4d}" for c in channels[:8]), file=sys.stderr)
    except OSError as e:
        sys.exit(f"joystick lost: {e}")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
