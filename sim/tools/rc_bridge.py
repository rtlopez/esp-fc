#!/usr/bin/env python3
"""Joystick to Esp-Fc SITL bridge, sends RcPacket (see lib/Hal/include/Hal/Sitl/Protocol.hpp) over UDP."""

import argparse
import json
import selectors
import socket
import struct
import sys
import time
from pathlib import Path

import evdev
from evdev import ecodes

PACKET = struct.Struct("<d16H")  # timestamp, 16 channels in us
CHANNELS = 16
AETR = {"roll": 0, "pitch": 1, "throttle": 2, "yaw": 3}
DEFAULT_MAP = "roll=ABS_RX,pitch=-ABS_RY,throttle=-ABS_Y,yaw=ABS_X"
DEFAULT_AUX = "aux1=BTN_SOUTH,aux2=BTN_EAST,aux3=BTN_WEST,aux4=BTN_NORTH"
DEADZONE = 0.03
PRESETS_FILE = Path(__file__).resolve().parent.parent / "config" / "rc_presets.json"


def normalize(value, lo, hi, invert=False, deadzone=0.0):
    """Map raw axis value to 1000..2000 us."""
    if hi == lo:
        return 1500
    x = 2.0 * (value - lo) / (hi - lo) - 1.0
    if abs(x) < deadzone:
        x = 0.0
    x = max(-1.0, min(1.0, -x if invert else x))
    return round(1500 + 500 * x)


def parse_map(text):
    result = {}
    for item in filter(None, text.split(",")):
        name, code = item.split("=")
        invert = code.startswith("-")
        result[name.strip()] = (code.lstrip("-").strip(), invert)
    return result


def parse_aux(text):
    """Split aux mapping into toggle buttons (BTN_*) and axes (ABS_*, optional '-')."""
    buttons, axes = {}, {}
    for item in filter(None, text.split(",")):
        name, code = item.split("=")
        idx = int(name.strip().removeprefix("aux")) - 1
        code = code.strip()
        if code.lstrip("-").startswith("ABS_"):
            axes[idx] = (code.lstrip("-"), code.startswith("-"))
        else:
            buttons[idx] = code
    return buttons, axes


def load_presets():
    try:
        return json.loads(PRESETS_FILE.read_text())
    except (OSError, ValueError) as e:
        sys.exit(f"cannot read presets {PRESETS_FILE}: {e}")


def match_preset(presets, dev_name):
    for name, preset in presets.items():
        if preset["match"].lower() in dev_name.lower():
            return name
    return None


def as_list(names):
    """evdev returns a list of aliases for some codes, e.g. BTN_SOUTH."""
    if names is None:
        return []
    return names if isinstance(names, list) else [names]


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


def pick_device(path, name, presets):
    if path:
        return evdev.InputDevice(path)
    devices = find_devices()
    if not name:
        for dev in devices:
            if match_preset(presets, dev.name):
                return dev
    for dev in devices:
        if not name or name.lower() in dev.name.lower():
            return dev
    sys.exit("no joystick found, use --list")


def main():
    presets = load_presets()
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--list", action="store_true", help="list joysticks and axes")
    ap.add_argument("--device", help="evdev path, e.g. /dev/input/event5")
    ap.add_argument("--name", help="select joystick by name substring")
    ap.add_argument(
        "--preset",
        choices=sorted(presets),
        help=f"mapping preset from {PRESETS_FILE.name}, by default matched by device name",
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9004)
    ap.add_argument("--rate", type=int, default=100, help="packets per second")
    ap.add_argument(
        "--map", help="axes, prefix code with '-' to invert, overrides preset"
    )
    ap.add_argument(
        "--aux",
        help="aux channels: BTN_* toggles, ABS_* maps the axis, overrides preset",
    )
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    if args.list:
        list_devices()
        return

    name = args.name or (presets[args.preset]["match"] if args.preset else None)
    dev = pick_device(args.device, name, presets)
    preset_name = args.preset or match_preset(presets, dev.name)
    preset = presets.get(preset_name, {})
    axes_cfg = parse_map(args.map or preset.get("axes", DEFAULT_MAP))
    aux_buttons, aux_axes = parse_aux(args.aux or preset.get("aux", DEFAULT_AUX))
    abs_info = {
        ecodes.ABS.get(c, c): i for c, i in dev.capabilities().get(ecodes.EV_ABS, [])
    }
    for name, (code, _) in axes_cfg.items():
        if name not in AETR or code not in abs_info:
            sys.exit(f"bad axis mapping {name}={code}, use --list")

    for idx in [i for i, (code, _) in aux_axes.items() if code not in abs_info]:
        print(f"warning: aux{idx + 1} axis {aux_axes[idx][0]} not found", file=sys.stderr)
        del aux_axes[idx]

    channels = [1500] * CHANNELS
    channels[AETR["throttle"]] = 1000
    for i in range(4, CHANNELS):
        channels[i] = 1000
    values = {code: info.value for code, info in abs_info.items()}

    targets = [
        (AETR[n], code, inv, 0.0 if n == "throttle" else DEADZONE)
        for n, (code, inv) in axes_cfg.items()
    ]
    targets += [(4 + i, code, inv, 0.0) for i, (code, inv) in aux_axes.items()]

    def update_axis(code_name):
        for ch, code, invert, dz in targets:
            if code == code_name:
                info = abs_info[code]
                channels[ch] = normalize(values[code], info.min, info.max, invert, dz)

    for code_name in abs_info:
        update_axis(code_name)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sel = selectors.DefaultSelector()
    sel.register(dev, selectors.EVENT_READ)
    period = 1.0 / args.rate
    next_send = time.monotonic()
    print(
        f"{dev.name} ({dev.path}) preset={preset_name or 'default'} "
        f"-> {args.host}:{args.port}",
        file=sys.stderr,
    )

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
                        for aux, btn in aux_buttons.items():
                            if btn in as_list(ecodes.BTN.get(ev.code, ecodes.KEY.get(ev.code))):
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
