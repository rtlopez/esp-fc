#!/usr/bin/env python3
"""Smoke test of the SITL firmware: MSP over TCP, sensors, rc input, arming and motor output."""

import socket
import struct
import subprocess
import sys
import threading
import time

PROGRAM = sys.argv[1] if len(sys.argv) > 1 else ".pio/build/sitl/program"
CLI = "sim/config/smoke.cli"
G = 9.80665
MSP_STATUS = 150  # also checks commands above 127 (char signedness)


def msp_request(cmd):
    return b"$M<" + bytes([0, cmd, cmd])


def msp_status():
    with socket.create_connection(("127.0.0.1", 5761), timeout=2) as s:
        s.sendall(msp_request(MSP_STATUS))
        time.sleep(0.2)
        data = s.recv(256)
    assert data[:3] == b"$M>", f"bad MSP response {data!r}"
    payload = data[5:-1]
    sensors = struct.unpack_from("<H", payload, 4)[0]
    flags = struct.unpack_from("<I", payload, 2 + 2 + 2 + 4 + 1 + 2 + 2 + 1 + 1)[0]
    return sensors, flags


def main():
    channels = [1500, 1500, 1000, 1500] + [1000] * 12
    stop = threading.Event()
    state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    motor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    motor_sock.bind(("127.0.0.1", 9002))
    motor_sock.setblocking(False)

    def feed():
        t0 = time.time()
        tick = 0
        while not stop.is_set():
            t = time.time() - t0
            state = struct.pack("18d", t, 0, 0, 0, 0, 0, G, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 101325.0)
            state_sock.sendto(state, ("127.0.0.1", 9003))
            if tick % 5 == 0:  # state at 500 Hz, rc at 100 Hz
                state_sock.sendto(struct.pack("<d16H", t, *channels), ("127.0.0.1", 9004))
            tick += 1
            time.sleep(0.002)

    def motors():
        last = None
        try:
            while True:
                last = struct.unpack("4f", motor_sock.recvfrom(64)[0])
        except BlockingIOError:
            return last

    prog = subprocess.Popen([PROGRAM, "--cli", CLI])
    threading.Thread(target=feed, daemon=True).start()
    failures = []

    def check(name, ok):
        print(("ok   " if ok else "FAIL ") + name)
        if not ok:
            failures.append(name)

    try:
        time.sleep(4)
        sensors, flags = msp_status()
        check("sensors acc+baro+gyro", sensors & 0x23 == 0x23)
        check("no arming blockers", flags == 0)
        check("motors idle at zero", motors() == (0.0, 0.0, 0.0, 0.0))

        channels[4] = 2000
        time.sleep(1)
        m = motors()
        check("armed, motors spinning at idle", m is not None and all(0.0 < x < 0.2 for x in m))

        channels[2] = 1300
        time.sleep(1)
        m = motors()
        check("throttle raises motors", m is not None and all(x > 0.25 for x in m))

        channels[2], channels[4] = 1000, 1000
        time.sleep(1)
        check("disarm stops motors", motors() == (0.0, 0.0, 0.0, 0.0))
    finally:
        stop.set()
        prog.send_signal(2)
        check("clean exit", prog.wait(timeout=5) == 0)

    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
