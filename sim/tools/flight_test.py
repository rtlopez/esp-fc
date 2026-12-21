#!/usr/bin/env python3
"""Closed-loop test: SITL firmware + Gazebo. Sends RC following a scenario file, prints state read over MSP.

Usage: flight_test.py [scenario], default sim/scenarios/hover.fly. Scenario format: see docs/sitl.md.
"""

import socket
import struct
import sys
import time
from pathlib import Path

MSP_STATUS_EX, MSP_MOTOR, MSP_ATTITUDE, MSP_ALTITUDE = 150, 104, 108, 109
DEFAULT_SCENARIO = Path(__file__).resolve().parent.parent / "scenarios" / "hover.fly"
CHANNEL_COUNT = 16
INITIAL_CHANNELS = [1500, 1500, 1000, 1500] + [1000] * 12
CHANNEL_NAMES = {"roll": 0, "pitch": 1, "thr": 2, "yaw": 3, "arm": 4, "angle": 5}
CHANNEL_NAMES.update({f"aux{i}": 3 + i for i in range(1, 13)})
CHANNEL_NAMES.update({f"ch{i}": i - 1 for i in range(1, CHANNEL_COUNT + 1)})
VALUE_NAMES = {"lo": 1000, "mid": 1500, "hi": 2000}


class ScenarioError(ValueError):
    pass


def _smoothstep(x):
    return x * x * (3 - 2 * x)


def _linear(x):
    return x


TRANSITIONS = {"lin": _linear, "smooth": _smoothstep}


class Stage:
    def __init__(self, start, duration, changes):
        self.start = start
        self.duration = duration
        self.changes = (
            changes  # channel index -> (target, shape function, transition time)
        )


class Scenario:
    """Stages of RC channel changes, a channel not listed in a stage keeps its value."""

    def __init__(self, stages):
        self.stages = stages
        self.duration = stages[-1].start + stages[-1].duration if stages else 0.0
        self._before = []
        state = list(INITIAL_CHANNELS)
        for stage in stages:
            self._before.append(list(state))
            for ch, (target, _, _) in stage.changes.items():
                state[ch] = target

    def channels(self, t):
        index = len(self.stages) - 1
        for i, stage in enumerate(self.stages):
            if t < stage.start + stage.duration:
                index = i
                break
        stage = self.stages[index]
        ch = list(self._before[index])
        elapsed = t - stage.start
        for i, (target, shape, span) in stage.changes.items():
            if span <= 0 or elapsed >= span:
                ch[i] = target
            elif elapsed > 0:
                ch[i] = round(ch[i] + (target - ch[i]) * shape(elapsed / span))
        return ch


def _parse_value(text):
    if text in VALUE_NAMES:
        return VALUE_NAMES[text]
    try:
        value = int(text)
    except ValueError:
        raise ScenarioError(f"invalid value '{text}'") from None
    if not 1000 <= value <= 2000:
        raise ScenarioError(f"value {value} out of range 1000..2000")
    return value


def _parse_transition(text):
    mode, _, span = text.rpartition(":")
    mode = mode or "lin"
    if mode not in TRANSITIONS:
        raise ScenarioError(
            f"unknown transition '{mode}', expected one of: {', '.join(TRANSITIONS)}"
        )
    try:
        seconds = float(span)
    except ValueError:
        raise ScenarioError(f"invalid transition time '{span}'") from None
    if seconds <= 0:
        raise ScenarioError("transition time must be positive")
    return TRANSITIONS[mode], seconds


def parse_scenario(text):
    stages = []
    start = 0.0
    for number, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#", 1)[0].split()
        if not line:
            continue
        try:
            try:
                duration = float(line[0])
            except ValueError:
                raise ScenarioError(f"invalid duration '{line[0]}'") from None
            if duration <= 0:
                raise ScenarioError("duration must be positive")
            changes = {}
            for item in line[1:]:
                name, sep, rest = item.partition("=")
                if not sep or name not in CHANNEL_NAMES:
                    raise ScenarioError(f"invalid channel assignment '{item}'")
                ch = CHANNEL_NAMES[name]
                if ch in changes:
                    raise ScenarioError(f"channel '{name}' set twice")
                value, _, transition = rest.partition("~")
                shape, span = (
                    _parse_transition(transition) if transition else (_linear, 0.0)
                )
                if span > duration:
                    raise ScenarioError(
                        f"transition of '{name}' is longer than the stage"
                    )
                changes[ch] = (_parse_value(value), shape, span)
        except ScenarioError as e:
            raise ScenarioError(f"line {number}: {e}") from None
        stages.append(Stage(start, duration, changes))
        start += duration
    if not stages:
        raise ScenarioError("scenario is empty")
    return Scenario(stages)


def load_scenario(path):
    try:
        return parse_scenario(Path(path).read_text())
    except OSError as e:
        raise ScenarioError(str(e)) from None
    except ScenarioError as e:
        raise ScenarioError(f"{path}: {e}") from None


def msp(sock, cmd):
    sock.sendall(b"$M<" + bytes([0, cmd, cmd]))
    time.sleep(0.02)
    data = sock.recv(512)
    return data[5:-1] if data[:3] == b"$M>" else b""


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_SCENARIO
    try:
        scenario = load_scenario(path)
    except ScenarioError as e:
        sys.exit(f"scenario error: {e}")
    rc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tcp = socket.create_connection(("127.0.0.1", 5761), timeout=2)
    t0 = time.time()
    last_print = 0
    while (t := time.time() - t0) < scenario.duration:
        ch = scenario.channels(t)
        rc.sendto(struct.pack("<d16H", t, *ch), ("127.0.0.1", 9004))
        if t - last_print >= 0.5:
            last_print = t
            status = msp(tcp, MSP_STATUS_EX)
            att = msp(tcp, MSP_ATTITUDE)
            alt = msp(tcp, MSP_ALTITUDE)
            mot = msp(tcp, MSP_MOTOR)
            fm = struct.unpack_from("<I", status, 6)[0] if len(status) >= 10 else -1
            flags = struct.unpack_from("<I", status, 17)[0] if len(status) >= 21 else -1
            if len(att) >= 6 and len(alt) >= 6 and len(mot) >= 8:
                roll, pitch, yaw = struct.unpack("<hhh", att[:6])
                z, vz = struct.unpack("<ih", alt[:6])
                m = struct.unpack("<4H", mot[:8])
                print(
                    f"t={t:5.1f} thr={ch[2]} z={z / 100:6.2f}m vz={vz / 100:8.2f} "
                    f"rpy=({roll / 10:6.1f},{pitch / 10:6.1f},{yaw:4.0f}) motors={m} fm=0x{fm:x} ad=0x{flags:x}",
                    flush=True,
                )
            else:
                print(f"t={t:5.1f} incomplete msp reply", flush=True)
        time.sleep(0.005)


if __name__ == "__main__":
    main()
