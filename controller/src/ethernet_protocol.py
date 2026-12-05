"""Binary command protocol shared by the desktop and Nucleo Ethernet firmware.

The packet bytes, command numbers and CRC are identical to the ESP-NOW link in
``ground/ground.ino`` / ``vehicle/vehicle.ino``. Ethernet uses TCP; binary
messages retain their fixed wire sizes and PING/PONG use newline framing.
"""

from __future__ import annotations

from dataclasses import dataclass
import secrets
import struct
from typing import Literal

PACKET_MAGIC = 0x314B4352  # "RCK1" little endian
ACK_MAGIC = 0x314B4341  # "ACK1" little endian
TELEMETRY_MAGIC = 0x314D4C54  # "TLM1" little endian

COMMAND_WIRE_SIZE = 18
ACK_WIRE_SIZE = 12
TELEMETRY_MAX = 200
TELEMETRY_WIRE_SIZE = 215

CMD_SERVO0 = 1
CMD_SERVO1 = 2
CMD_BOTH = 3
CMD_IGN = 4
CMD_SV0_OFF = 10
CMD_SV0_ON = 11
CMD_SV1_OFF = 12
CMD_SV1_ON = 13
CMD_BOTH_OFF = 14
CMD_BOTH_ON = 15
CMD_IGN_OFF = 16
CMD_IGN_ARM = 17
CMD_IGN_ON = 18
CMD_ALL_OFF = 19

TEST_COMMANDS = {
    "1": CMD_SERVO0,
    "2": CMD_SERVO1,
    "3": CMD_BOTH,
    "4": CMD_IGN,
}
LIVE_COMMANDS = {
    "SV0_OFF": CMD_SV0_OFF,
    "SV0_ON": CMD_SV0_ON,
    "SV1_OFF": CMD_SV1_OFF,
    "SV1_ON": CMD_SV1_ON,
    "BOTH_OFF": CMD_BOTH_OFF,
    "BOTH_ON": CMD_BOTH_ON,
    "IGN_OFF": CMD_IGN_OFF,
    "IGN_ARM": CMD_IGN_ARM,
    "IGN_ON": CMD_IGN_ON,
    "ALL_OFF": CMD_ALL_OFF,
}

_COMMAND_BODY = struct.Struct("<IIBBHHH")
_ACK_BODY = struct.Struct("<IIBB")
_TELEMETRY_BODY = struct.Struct("<IIIB")
_U16 = struct.Struct("<H")

SERVO_HOLD_MS = 500
IGN_ON_MS = 1000
DEFAULT_OPEN_US = 1800  # ground/ground.ino boot default
DEFAULT_IGN_ARM_MS = 5000
MAX_IGN_ARM_MS = 60000


class ProtocolError(ValueError):
    """A desktop command could not be encoded."""


@dataclass(frozen=True)
class Command:
    token: int
    cmd: int
    mode: Literal[0, 1]
    hold_ms: int
    servo0_pulse_us: int
    servo1_pulse_us: int

    def encode(self) -> bytes:
        body = _COMMAND_BODY.pack(
            PACKET_MAGIC,
            self.token,
            self.cmd,
            self.mode,
            self.hold_ms,
            self.servo0_pulse_us,
            self.servo1_pulse_us,
        )
        return body + _U16.pack(crc16_ccitt_false(body))


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xffff, no reflection/xorout."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _new_token() -> int:
    return secrets.randbits(32) or 1


def encode_command(
    line: str,
    *,
    token: int | None = None,
    fill_target_us: int = DEFAULT_OPEN_US,
    srv_target_us: int = DEFAULT_OPEN_US,
) -> bytes:
    """Translate an existing ground-serial command line into TCP bytes.

    ``PING`` is transport-level ASCII terminated by newline. All other commands
    use the exact binary ESP-NOW command packet, whose wire size frames it on
    the TCP stream.
    """
    if not isinstance(line, str):
        raise ProtocolError("command must be text")
    line = line.strip().upper()
    if not line:
        raise ProtocolError("empty command")
    if len(line) > 63:
        raise ProtocolError("command too long")
    if line == "PING":
        return b"PING\n"

    fill = int(fill_target_us)
    srv = int(srv_target_us)
    if not (500 <= fill <= 2500 and 500 <= srv <= 2500):
        raise ProtocolError("servo targets out of range")

    hold_ms = SERVO_HOLD_MS
    mode: Literal[0, 1] = 0

    if line == "IGN_ARM" or line.startswith("IGN_ARM:"):
        mode = 1
        hold_ms = DEFAULT_IGN_ARM_MS
        if ":" in line:
            value = line.split(":", 1)[1]
            if not value or not value.isdigit():
                raise ProtocolError("invalid IGN_ARM countdown")
            requested = int(value)
            if 0 < requested <= MAX_IGN_ARM_MS:
                hold_ms = requested
        line = "IGN_ARM"
    elif ":" in line:
        # Optional per-command servo targets: COMMAND:<fill>,<srv>.
        line, targets = line.split(":", 1)
        parts = targets.split(",")
        if len(parts) != 2 or not all(part and part.isdigit() for part in parts):
            raise ProtocolError("invalid servo targets")
        fill, srv = (int(part) for part in parts)
        if not (500 <= fill <= 2500 and 500 <= srv <= 2500):
            raise ProtocolError("servo targets out of range")

    if line in TEST_COMMANDS:
        cmd = TEST_COMMANDS[line]
        if line == "4":
            hold_ms = IGN_ON_MS
    elif line in LIVE_COMMANDS:
        cmd = LIVE_COMMANDS[line]
        mode = 1
    else:
        raise ProtocolError("unknown command")

    command_token = _new_token() if token is None else int(token)
    if not 1 <= command_token <= 0xFFFFFFFF:
        raise ProtocolError("token must be a nonzero uint32")

    return Command(
        token=command_token,
        cmd=cmd,
        mode=mode,
        hold_ms=hold_ms,
        servo0_pulse_us=fill,
        servo1_pulse_us=srv,
    ).encode()


def decode_command(data: bytes) -> Command | None:
    if len(data) != COMMAND_WIRE_SIZE:
        return None
    body, crc_bytes = data[:-2], data[-2:]
    magic, token, cmd, mode, hold_ms, fill, srv = _COMMAND_BODY.unpack(body)
    if (
        magic != PACKET_MAGIC
        or token == 0
        or mode not in (0, 1)
        or _U16.unpack(crc_bytes)[0] != crc16_ccitt_false(body)
    ):
        return None
    return Command(token, cmd, mode, hold_ms, fill, srv)


def decode_ack(data: bytes) -> str | None:
    if len(data) != ACK_WIRE_SIZE:
        return None
    body, crc_bytes = data[:-2], data[-2:]
    magic, token, cmd, accepted = _ACK_BODY.unpack(body)
    if (
        magic != ACK_MAGIC
        or token == 0
        or accepted not in (0, 1)
        or _U16.unpack(crc_bytes)[0] != crc16_ccitt_false(body)
    ):
        return None
    return f"ACK {token} {cmd} {accepted}"


def decode_telemetry(data: bytes) -> str | None:
    if len(data) != TELEMETRY_WIRE_SIZE:
        return None
    body, crc_bytes = data[:-2], data[-2:]
    magic, sequence, uptime_ms, length = _TELEMETRY_BODY.unpack(body[:13])
    if magic != TELEMETRY_MAGIC or not 1 <= length <= TELEMETRY_MAX:
        return None
    if _U16.unpack(crc_bytes)[0] != crc16_ccitt_false(body):
        return None
    payload = body[13 : 13 + length]
    if any(byte < 32 or byte > 126 for byte in payload):
        return None
    return f"TLM {sequence} {uptime_ms} {payload.decode('ascii')}"


def decode_response(data: bytes) -> str | None:
    """Decode one complete Nucleo response into the desktop line protocol."""
    if data in (b"PONG", b"PONG\n", b"PONG\r\n"):
        return "PONG"
    if len(data) == ACK_WIRE_SIZE:
        return decode_ack(data)
    if len(data) == TELEMETRY_WIRE_SIZE:
        return decode_telemetry(data)
    return None


class ResponseStreamDecoder:
    """Frame arbitrary TCP chunks into PONG lines, ACK1, and TLM1 packets."""

    _MAGICS = (b"PONG", b"ACK1", b"TLM1")

    def __init__(self) -> None:
        self._buffer = bytearray()

    def reset(self) -> None:
        self._buffer.clear()

    def feed(self, chunk: bytes) -> list[str]:
        self._buffer.extend(chunk)
        decoded: list[str] = []
        while self._buffer:
            if self._buffer.startswith(b"PONG"):
                end = self._buffer.find(b"\n")
                if end < 0:
                    if len(self._buffer) <= 6:
                        break
                    del self._buffer[0]
                    continue
                packet = bytes(self._buffer[: end + 1])
                del self._buffer[: end + 1]
                line = decode_response(packet)
                if line is not None:
                    decoded.append(line)
                continue

            if self._buffer.startswith(b"ACK1"):
                size = ACK_WIRE_SIZE
            elif self._buffer.startswith(b"TLM1"):
                size = TELEMETRY_WIRE_SIZE
            else:
                # A TCP read can split a magic across chunks. Keep a suffix
                # that could become a magic; otherwise discard garbage until
                # the next recognizable frame.
                if any(magic.startswith(self._buffer) for magic in self._MAGICS):
                    break
                next_marker = min(
                    (idx for magic in self._MAGICS
                     if (idx := self._buffer.find(magic, 1)) >= 0),
                    default=-1,
                )
                if next_marker >= 0:
                    del self._buffer[:next_marker]
                    continue
                keep = 0
                for size_candidate in range(1, min(len(self._buffer), 5)):
                    suffix = bytes(self._buffer[-size_candidate:])
                    if any(magic.startswith(suffix) for magic in self._MAGICS):
                        keep = size_candidate
                if keep:
                    del self._buffer[:-keep]
                else:
                    self._buffer.clear()
                break

            if len(self._buffer) < size:
                break
            packet = bytes(self._buffer[:size])
            del self._buffer[:size]
            line = decode_response(packet)
            if line is not None:
                decoded.append(line)
        return decoded
