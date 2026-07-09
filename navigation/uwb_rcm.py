"""Minimal client for Time Domain / Humatics PulsON P440 RCM ranging modules.

Wire format and opcodes verified against the vendor's own reference driver
(ashariati/pulson_ros, itself derived from Time Domain's official sample C
SDK) AND confirmed live against real hardware on this rover on 2026-07-09:
a GET_CONFIG_REQUEST round-trip returned a well-formed GET_CONFIG_CONFIRM
whose first field decoded (big-endian uint32) to 106 - the module's own USB
serial number - proving both the framing and the payload byte order.

Framing: 0xA5 0xA5 sync, 2-byte big-endian payload length, payload,
2-byte big-endian CRC16 (poly 0x1021) over the payload only.

NOT yet live-tested: SEND_RANGE_REQUEST / FULL_RANGE_INFO (ranging itself).
The opcodes and struct layout below are transcribed from the vendor header
(hostInterfaceRCM.h) with the same big-endian assumption that was verified
for GET_CONFIG - very likely correct, but confirm on hardware before trusting
range values for anything.
"""
import struct
import time

RCM_GET_CONFIG_REQUEST = 0x0002
RCM_GET_CONFIG_CONFIRM = 0x0102
RCM_SEND_RANGE_REQUEST = 0x0003
RCM_SEND_RANGE_REQUEST_CONFIRM = 0x0103
RCM_FULL_RANGE_INFO = 0x0201

# rangeStatus values from Time Domain's hostInterfaceRCM.h.
RANGE_STATUS_OK = 0


def crc16(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def build_packet(msg_type: int, msg_id: int, body: bytes = b"") -> bytes:
    payload = struct.pack(">HH", msg_type, msg_id) + body
    return b"\xa5\xa5" + struct.pack(">H", len(payload)) + payload + struct.pack(">H", crc16(payload))


def read_packet(ser, timeout_s: float = 1.0) -> bytes | None:
    """Read one framed packet, return its payload (without sync/length/CRC), or None on timeout."""
    deadline = time.monotonic() + timeout_s
    sync_count = 0
    while time.monotonic() < deadline:
        b = ser.read(1)
        if not b:
            continue
        if b[0] == 0xA5:
            sync_count += 1
            if sync_count == 2:
                break
        else:
            sync_count = 0
    else:
        return None

    length_bytes = ser.read(2)
    if len(length_bytes) < 2:
        return None
    length = struct.unpack(">H", length_bytes)[0]

    payload = ser.read(length)
    if len(payload) < length:
        return None

    return payload


class RcmClient:
    """Talks to one PulsON P440/P410 module over its USB-serial RCM interface."""

    def __init__(self, ser):
        self._ser = ser
        self._next_msg_id = 1

    def _send(self, msg_type: int, body: bytes = b"") -> int:
        msg_id = self._next_msg_id
        self._next_msg_id = (self._next_msg_id + 1) & 0xFFFF
        self._ser.write(build_packet(msg_type, msg_id, body))
        return msg_id

    def get_config(self, timeout_s: float = 1.0) -> dict | None:
        """Verified live on hardware. Returns the module's own nodeId (and raw payload)."""
        self._send(RCM_GET_CONFIG_REQUEST)
        payload = read_packet(self._ser, timeout_s)
        if payload is None:
            return None

        msg_type, msg_id = struct.unpack(">HH", payload[0:4])
        if msg_type != RCM_GET_CONFIG_CONFIRM:
            return None

        node_id, integration_index, antenna_mode, code_channel = struct.unpack(
            ">IHBB", payload[4:12]
        )
        return {
            "node_id": node_id,
            "integration_index": integration_index,
            "antenna_mode": antenna_mode,
            "code_channel": code_channel,
        }

    def range_to(self, responder_node_id: int, timeout_s: float = 1.0) -> float | None:
        """Request a range measurement to another node. Returns distance in meters, or None.

        UNVERIFIED against real hardware - the request opcode/struct layout is
        transcribed from the vendor header, not yet tested. Test with a known
        anchor distance before trusting this for trilateration.
        """
        body = struct.pack(">IBB", responder_node_id, 0, 0)  # responderId, antennaMode, reserved
        self._send(RCM_SEND_RANGE_REQUEST, body)

        payload = read_packet(self._ser, timeout_s)
        if payload is None:
            return None

        msg_type, msg_id = struct.unpack(">HH", payload[0:4])
        if msg_type != RCM_FULL_RANGE_INFO:
            return None

        responder_id, range_status, antenna_mode, stopwatch_time = struct.unpack(
            ">IBBH", payload[4:12]
        )
        if range_status != RANGE_STATUS_OK:
            return None

        precision_range_mm = struct.unpack(">I", payload[12:16])[0]
        return precision_range_mm / 1000.0
