#!/usr/bin/env python3
"""Closed-loop test: SITL firmware + Gazebo. Sends RC (arm, angle, throttle ramp), prints state read over MSP."""

import socket
import struct
import sys
import time

MSP_STATUS_EX, MSP_MOTOR, MSP_ATTITUDE, MSP_ALTITUDE = 150, 104, 108, 109
ARM_AT, RAMP_AT, YAW_AT, HOVER_AT, CUT_AT, END_AT = 4.0, 5.0, 7.0, 10.0, 15.0, 20.0
LIFTOFF_THROTTLE = int(sys.argv[1]) if len(sys.argv) > 1 else 1410
HOVER_THROTTLE = 1390
MIN_THROTTLE = 1000


def msp(sock, cmd):
    sock.sendall(b"$M<" + bytes([0, cmd, cmd]))
    time.sleep(0.02)
    data = sock.recv(512)
    return data[5:-1] if data[:3] == b"$M>" else b""


def main():
    rc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tcp = socket.create_connection(("127.0.0.1", 5761), timeout=2)
    t0 = time.time()
    last_print = 0
    while (t := time.time() - t0) < END_AT:
        ch = [1500, 1500, 1000, 1500] + [1000] * 12
        if t > ARM_AT:
            ch[4] = 2000
            ch[5] = 1500
        if t > RAMP_AT:
            ch[2] = min(LIFTOFF_THROTTLE, MIN_THROTTLE + int((t - RAMP_AT) * 250))
        if t > YAW_AT:
            ch[3] = 1550
        if t > HOVER_AT:
            ch[2] = HOVER_THROTTLE
        if t > CUT_AT:
            ch[3] = 1500
            ch[2] = MIN_THROTTLE
        rc.sendto(struct.pack("<d16H", t, *ch), ("127.0.0.1", 9004))
        if t - last_print >= 0.5:
            last_print = t
            status = msp(tcp, MSP_STATUS_EX)
            att = msp(tcp, MSP_ATTITUDE)
            alt = msp(tcp, MSP_ALTITUDE)
            mot = msp(tcp, MSP_MOTOR)
            flags = struct.unpack_from("<I", status, 17)[0] if len(status) >= 21 else -1
            if len(att) >= 6 and len(alt) >= 6 and len(mot) >= 8:
                roll, pitch, yaw = struct.unpack("<hhh", att[:6])
                z, vz = struct.unpack("<ih", alt[:6])
                m = struct.unpack("<4H", mot[:8])
                print(
                    f"t={t:5.1f} thr={ch[2]} z={z / 100:6.2f}m vz={vz / 100:8.2f} "
                    f"rpy=({roll / 10:6.1f},{pitch / 10:6.1f},{yaw:4.0f}) motors={m} adflags=0x{flags:x}",
                    flush=True,
                )
            else:
                print(f"t={t:5.1f} incomplete msp reply", flush=True)
        time.sleep(0.005)


if __name__ == "__main__":
    main()
