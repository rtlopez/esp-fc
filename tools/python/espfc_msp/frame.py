from dataclasses import dataclass

MSP_STATE_IDLE = 0
MSP_STATE_HEADER_START = 1
MSP_STATE_HEADER_M = 2
MSP_STATE_HEADER_V1 = 3
MSP_STATE_PAYLOAD_V1 = 4
MSP_STATE_CHECKSUM_V1 = 5
MSP_STATE_HEADER_X = 6
MSP_STATE_HEADER_V2 = 7
MSP_STATE_PAYLOAD_V2 = 8
MSP_STATE_CHECKSUM_V2 = 9
MSP_STATE_RECEIVED = 10

MSP_TYPE_CMD = 0
MSP_TYPE_REPLY = 1

MSP_V1 = 0
MSP_V2 = 1


@dataclass
class ParsedFrame:
    version: int
    direction: int
    frame_type: int
    flags: int
    cmd: int
    payload: bytes
    checksum: int
    raw: bytes

    @property
    def header_length(self) -> int:
        return 5 if self.version == MSP_V1 else 8

    @property
    def header(self) -> bytes:
        return self.raw[: self.header_length]


class MspParser:
    def __init__(self) -> None:
        self.reset(full=True)

    def reset(self, full: bool = False) -> None:
        self.state = MSP_STATE_IDLE
        self.version = MSP_V1
        self.direction = MSP_TYPE_CMD
        self.frame_type = 0
        self.flags = 0
        self.cmd = 0
        self.expected = 0
        self.received = 0
        self.checksum = 0
        self.checksum2 = 0
        self.buffer = bytearray()
        self.raw = bytearray() if full else self.raw[:0]

    def feed(self, byte: int):
        c = byte & 0xFF

        if self.state == MSP_STATE_IDLE:
            if c == ord("$"):
                self.raw = bytearray((c,))
                self.state = MSP_STATE_HEADER_START
            return None

        if self.state == MSP_STATE_HEADER_START:
            self.received = 0
            self.checksum = 0
            self.checksum2 = 0
            self.buffer = bytearray()
            self.raw.append(c)
            if c == ord("M"):
                self.version = MSP_V1
                self.state = MSP_STATE_HEADER_M
            elif c == ord("X"):
                self.version = MSP_V2
                self.state = MSP_STATE_HEADER_X
            else:
                self.reset()
            return None

        if self.state == MSP_STATE_HEADER_M:
            self.raw.append(c)
            if c == ord(">"):
                self.direction = MSP_TYPE_REPLY
                self.frame_type = c
                self.state = MSP_STATE_HEADER_V1
            elif c == ord("<"):
                self.direction = MSP_TYPE_CMD
                self.frame_type = c
                self.state = MSP_STATE_HEADER_V1
            elif c == ord("!"):
                self.direction = MSP_TYPE_REPLY
                self.frame_type = c
                self.state = MSP_STATE_HEADER_V1
            else:
                self.reset()
            return None

        if self.state == MSP_STATE_HEADER_X:
            self.raw.append(c)
            if c == ord(">"):
                self.direction = MSP_TYPE_REPLY
                self.frame_type = c
                self.state = MSP_STATE_HEADER_V2
            elif c == ord("<"):
                self.direction = MSP_TYPE_CMD
                self.frame_type = c
                self.state = MSP_STATE_HEADER_V2
            elif c == ord("!"):
                self.direction = MSP_TYPE_REPLY
                self.frame_type = c
                self.state = MSP_STATE_HEADER_V2
            else:
                self.reset()
            return None

        if self.state == MSP_STATE_HEADER_V1:
            self.buffer.append(c)
            self.raw.append(c)
            self.received += 1
            self.checksum ^= c
            if self.received == 2:
                self.expected = self.buffer[0]
                self.cmd = self.buffer[1]
                self.received = 0
                self.buffer = bytearray()
                self.state = (
                    MSP_STATE_PAYLOAD_V1
                    if self.expected > 0
                    else MSP_STATE_CHECKSUM_V1
                )
            return None

        if self.state == MSP_STATE_PAYLOAD_V1:
            self.buffer.append(c)
            self.raw.append(c)
            self.received += 1
            self.checksum ^= c
            if self.received == self.expected:
                self.state = MSP_STATE_CHECKSUM_V1
            return None

        if self.state == MSP_STATE_CHECKSUM_V1:
            self.raw.append(c)
            if self.checksum != c:
                self.reset()
                return None
            frame = ParsedFrame(
                version=self.version,
                direction=self.direction,
                frame_type=self.frame_type,
                flags=0,
                cmd=self.cmd,
                payload=bytes(self.buffer),
                checksum=c,
                raw=bytes(self.raw),
            )
            self.state = MSP_STATE_RECEIVED
            self.reset()
            return frame

        if self.state == MSP_STATE_HEADER_V2:
            self.buffer.append(c)
            self.raw.append(c)
            self.received += 1
            self.checksum2 = crc8_dvb_s2(self.checksum2, c)
            if self.received == 5:
                self.flags = self.buffer[0]
                self.cmd = self.buffer[1] | (self.buffer[2] << 8)
                self.expected = self.buffer[3] | (self.buffer[4] << 8)
                self.received = 0
                self.buffer = bytearray()
                self.state = (
                    MSP_STATE_PAYLOAD_V2
                    if self.expected > 0
                    else MSP_STATE_CHECKSUM_V2
                )
            return None

        if self.state == MSP_STATE_PAYLOAD_V2:
            self.buffer.append(c)
            self.raw.append(c)
            self.received += 1
            self.checksum2 = crc8_dvb_s2(self.checksum2, c)
            if self.received == self.expected:
                self.state = MSP_STATE_CHECKSUM_V2
            return None

        if self.state == MSP_STATE_CHECKSUM_V2:
            self.raw.append(c)
            if self.checksum2 != c:
                self.reset()
                return None
            frame = ParsedFrame(
                version=self.version,
                direction=self.direction,
                frame_type=self.frame_type,
                flags=self.flags,
                cmd=self.cmd,
                payload=bytes(self.buffer),
                checksum=c,
                raw=bytes(self.raw),
            )
            self.state = MSP_STATE_RECEIVED
            self.reset()
            return frame

        self.reset()
        return None


def crc8_dvb_s2(crc: int, value: int) -> int:
    crc ^= value & 0xFF
    for _ in range(8):
        if crc & 0x80:
            crc = ((crc << 1) ^ 0xD5) & 0xFF
        else:
            crc = (crc << 1) & 0xFF
    return crc


@dataclass
class RequestFrame:
    version: int
    header: bytes
    payload: bytes
    checksum: int

    @property
    def raw(self) -> bytes:
        return self.header + self.payload + bytes((self.checksum,))


def build_request(cmd: int, payload: bytes = b"") -> RequestFrame:
    if cmd <= 0xFF and len(payload) <= 0xFF:
        header = bytes((ord("$"), ord("M"), ord("<"), len(payload), cmd))
        checksum = 0
        for value in header[3:] + payload:
            checksum ^= value
        return RequestFrame(MSP_V1, header, payload, checksum)

    header = bytes(
        (
            ord("$"),
            ord("X"),
            ord("<"),
            0,
            cmd & 0xFF,
            (cmd >> 8) & 0xFF,
            len(payload) & 0xFF,
            (len(payload) >> 8) & 0xFF,
        )
    )
    checksum = 0
    for value in header[3:] + payload:
        checksum = crc8_dvb_s2(checksum, value)
    return RequestFrame(MSP_V2, header, payload, checksum)
