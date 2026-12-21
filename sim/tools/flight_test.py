#!/usr/bin/env python3
"""Closed-loop test: SITL firmware + Gazebo. Sends RC following a scenario file, prints state read over MSP.

Usage: flight_test.py [scenario], default sim/scenarios/hover.fly. Scenario format: see docs/sitl.md.
"""

import selectors
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "python"))
from espfc_msp.frame import MSP_TYPE_REPLY, MspParser, build_request
from espfc_sim.scenario import ScenarioError, load_scenario

MSP_STATUS_EX, MSP_MOTOR, MSP_ATTITUDE, MSP_ALTITUDE = 150, 104, 108, 109
STATUS_CMDS = (MSP_STATUS_EX, MSP_ATTITUDE, MSP_ALTITUDE, MSP_MOTOR)
MSP_ADDR = ("127.0.0.1", 5761)
RC_ADDR = ("127.0.0.1", 9004)
RC_PERIOD = 0.005
STATUS_PERIOD = 0.5
DEFAULT_SCENARIO = Path(__file__).resolve().parent.parent / "scenarios" / "hover.fly"


class MspClient:
    def __init__(self, sock):
        self.sock = sock
        self.parser = MspParser()
        self.replies = {}

    def request(self, cmds):
        self.replies = {}
        self.sock.sendall(b"".join(build_request(cmd).raw for cmd in cmds))

    def read(self):
        data = self.sock.recv(4096)
        if not data:
            raise ConnectionError("MSP connection closed")
        for byte in data:
            frame = self.parser.feed(byte)
            if frame and frame.direction == MSP_TYPE_REPLY:
                self.replies[frame.cmd] = frame.payload

    def complete(self):
        return all(cmd in self.replies for cmd in STATUS_CMDS)


def format_status(t, thr, replies):
    status = replies.get(MSP_STATUS_EX, b"")
    att = replies.get(MSP_ATTITUDE, b"")
    alt = replies.get(MSP_ALTITUDE, b"")
    mot = replies.get(MSP_MOTOR, b"")
    fm = struct.unpack_from("<I", status, 6)[0] if len(status) >= 10 else -1
    flags = struct.unpack_from("<I", status, 17)[0] if len(status) >= 21 else -1
    if len(att) >= 6 and len(alt) >= 6 and len(mot) >= 8:
        roll, pitch, yaw = struct.unpack("<hhh", att[:6])
        z, vz = struct.unpack("<ih", alt[:6])
        m = struct.unpack("<4H", mot[:8])
        return (
            f"t={t:5.1f} thr={thr} z={z / 100:6.2f}m vz={vz / 100:8.2f} "
            f"rpy=({roll / 10:6.1f},{pitch / 10:6.1f},{yaw:4.0f}) motors={m} fm=0x{fm:x} ad=0x{flags:x}"
        )
    return f"t={t:5.1f} incomplete msp reply"


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_SCENARIO
    try:
        scenario = load_scenario(path)
    except ScenarioError as e:
        sys.exit(f"scenario error: {e}")
    rc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tcp = socket.create_connection(MSP_ADDR, timeout=2)
    tcp.setblocking(False)
    msp = MspClient(tcp)
    sel = selectors.DefaultSelector()
    sel.register(tcp, selectors.EVENT_READ)
    t0 = time.monotonic()
    next_rc = next_status = 0.0
    pending = None
    while (t := time.monotonic() - t0) < scenario.duration:
        ch = scenario.channels(t)
        if t >= next_rc:
            rc.sendto(struct.pack("<d16H", t, *ch), RC_ADDR)
            next_rc = max(next_rc + RC_PERIOD, t)
        if t >= next_status:
            if pending:
                print(f"t={pending[0]:5.1f} incomplete msp reply", flush=True)
            msp.request(STATUS_CMDS)
            pending = (t, ch[2])
            next_status = max(next_status + STATUS_PERIOD, t)
        for _ in sel.select(max(0.0, min(next_rc, next_status) - t)):
            msp.read()
        if pending and msp.complete():
            print(format_status(pending[0], pending[1], msp.replies), flush=True)
            pending = None


if __name__ == "__main__":
    main()
