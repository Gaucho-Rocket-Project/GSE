"""Binary UDP protocol shared by the desktop and Nucleo Ethernet firmware.

The packet bytes, command numbers and CRC are identical to the ESP-NOW link in
``ground/ground.ino`` / ``vehicle/vehicle.ino``.  Only the transport changes:
the laptop sends command datagrams directly to the Nucleo and receives ACK and
telemetry datagrams on the same socket.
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
    """Translate the existing ground-serial command line into a UDP datagram.

    ``PING`` is transport-level and is returned as ASCII so the caller can send
    it without constructing a packet.  All other commands use the exact binary
    ESP-NOW command packet.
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
    """Decode a Nucleo response into the existing desktop line protocol."""
    if data in (b"PONG", b"PONG\n", b"PONG\r\n"):
        return "PONG"
    if len(data) == ACK_WIRE_SIZE:
        return decode_ack(data)
    if len(data) == TELEMETRY_WIRE_SIZE:
        return decode_telemetry(data)
    return None
