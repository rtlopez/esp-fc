#!/usr/bin/env python3
# Requires pyserial: install with `python3 -m pip install pyserial`
# On Ubuntu you can also install it with `sudo apt install python3-serial`
import argparse
import sys
import time
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools" / "python"))
from espfc_msp.frame import MSP_TYPE_REPLY, MspParser, ParsedFrame, RequestFrame, build_request

"""
MSP debug script
"""

TIMEOUT_SECONDS = 3.0
DATAFLASH_TIMEOUT_SECONDS = 0.5
DATAFLASH_RETRIES = 0
MSP_DATAFLASH_SUMMARY = 70
MSP_DATAFLASH_READ = 71
DATAFLASH_READ_SIZE = 256

def parse_message_id(value: str) -> int:
    try:
        cmd = int(value, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid message id: {value}") from exc
    if not 0 <= cmd <= 0xFFFF:
        raise argparse.ArgumentTypeError("message id must be in range 0..65535")
    return cmd


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    commands = parser.add_subparsers(dest="action", required=True)

    send_parser = commands.add_parser("send")
    send_parser.add_argument("message_id", type=parse_message_id, help="Message ID to read")

    get_log_parser = commands.add_parser("get_log")
    get_log_parser.add_argument("--logfile", required=True, help="Output Blackbox log file")
    return parser.parse_args()


def read_response(ser: serial.Serial, expected_cmd: int, timeout: float) -> ParsedFrame:
    parser = MspParser()
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(
                f"timeout waiting for response to message {expected_cmd}"
            )
        ser.timeout = max(0.0, min(remaining, 0.2))
        chunk = ser.read(max(1, ser.in_waiting))
        if not chunk:
            continue
        for byte in chunk:
            frame = parser.feed(byte)
            if (
                frame
                and frame.direction == MSP_TYPE_REPLY
                and frame.cmd == expected_cmd
            ):
                return frame


def open_serial(port: str, baud: int) -> serial.Serial:
    try:
        return serial.Serial(
            port=port,
            baudrate=baud,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            bytesize=serial.EIGHTBITS,
            timeout=0.2,
            write_timeout=1.0,
        )
    except (serial.SerialException, ValueError) as exc:
        raise OSError(f"failed to open serial port {port}: {exc}") from exc


def format_bytes(data: bytes) -> str:
    return " ".join(f"{byte:02X}" for byte in data)


def response_marker(response: ParsedFrame) -> str:
    return "!" if response.frame_type == ord("!") else ">"


def format_header(header: bytes) -> str:
    result = header[0:3].decode("ascii")
    result += " " + " ".join(f"{byte:02X}" for byte in header[0:])
    return result


def print_frame_parts(request: RequestFrame, response: ParsedFrame) -> None:
    marker = response_marker(response)
    print(
        "<",
        format_header(request.header),
        "..",
        format_bytes(bytes((request.checksum,))),
    )
    print("<", format_bytes(request.payload))
    print(
        marker,
        format_header(response.header),
        "..",
        format_bytes(bytes((response.checksum,))),
    )
    print(marker, format_bytes(response.payload))


def send_request(
    ser: serial.Serial,
    cmd: int,
    payload: bytes = b"",
    timeout: float = TIMEOUT_SECONDS,
    retries: int = 0,
) -> tuple[RequestFrame, ParsedFrame]:
    request = build_request(cmd, payload)
    for attempt in range(retries + 1):
        ser.write(request.raw)
        ser.flush()
        try:
            response = read_response(ser, cmd, timeout)
            break
        except TimeoutError:
            if attempt == retries:
                raise
            ser.reset_input_buffer()
    if response.frame_type == ord("!"):
        raise ValueError(f"MSP command {cmd} failed")
    return request, response


def read_u16(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset : offset + 2], "little")


def read_u32(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset : offset + 4], "little")


def get_log(ser: serial.Serial, logfile: str) -> int:
    _, summary = send_request(ser, MSP_DATAFLASH_SUMMARY)
    if len(summary.payload) < 13:
        raise ValueError("invalid MSP_DATAFLASH_SUMMARY response")

    flags = summary.payload[0]
    flash_size = read_u32(summary.payload, 5)
    log_size = read_u32(summary.payload, 9)
    print(f"Flags: {flags:02X}, Flash size: {flash_size}, Log size: {log_size}")
    if flags & 2 == 0:
        raise ValueError("dataflash is not supported")
    if flags & 1 == 0:
        raise ValueError("dataflash is not ready")
    if log_size > flash_size:
        raise ValueError("invalid dataflash size in summary")

    address = 0
    with open(logfile, "wb") as output:
        while address < log_size:
            requested = min(DATAFLASH_READ_SIZE, log_size - address)
            payload = (
                address.to_bytes(4, "little")
                + requested.to_bytes(2, "little")
                + b"\x00"
            )
            _, response = send_request(
                ser,
                MSP_DATAFLASH_READ,
                payload,
                DATAFLASH_TIMEOUT_SECONDS,
                DATAFLASH_RETRIES,
            )
            if len(response.payload) < 7:
                raise ValueError("invalid MSP_DATAFLASH_READ response")

            response_address = read_u32(response.payload, 0)
            read_length = read_u16(response.payload, 4)
            compression = response.payload[6]
            data = response.payload[7:]
            print(f"addr: {response_address:08X}/{log_size:08X}, length: {read_length}")
            if response_address != address:
                raise ValueError(
                    f"unexpected dataflash address {response_address:08X}, expected {address:08X}"
                )
            if compression != 0:
                raise ValueError(f"unsupported dataflash compression method {compression}")
            if read_length != len(data) or read_length > requested:
                raise ValueError("invalid data length in MSP_DATAFLASH_READ response")
            if read_length == 0:
                raise ValueError(f"dataflash read stopped at address {address}")

            output.write(data)
            address += read_length

    print(f"Saved {address} bytes to {logfile}")
    return 0


def main() -> int:
    args = parse_args()
    ser = open_serial(args.port, args.baud)
    try:
        if args.action == "get_log":
            return get_log(ser, args.logfile)
        request, response = send_request(ser, args.message_id)
    finally:
        ser.close()
    print_frame_parts(request, response)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, TimeoutError, ValueError, serial.SerialException) as exc:
        print(str(exc), file=sys.stderr)
        raise SystemExit(1)
