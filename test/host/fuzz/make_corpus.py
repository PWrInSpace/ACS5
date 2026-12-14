"""Write the fuzz_ubx_parse seed corpus: a NAV-PVT frame with a 3D fix, an ACK-ACK and a NAK."""

import struct
import sys
from pathlib import Path


def frame(msg_class: int, msg_id: int, payload: bytes) -> bytes:
    """A complete UBX frame: sync, header, payload and Fletcher-8 checksum."""
    body = struct.pack("<BBH", msg_class, msg_id, len(payload)) + payload
    ck_a = ck_b = 0
    for byte in body:
        ck_a = (ck_a + byte) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return b"\xb5\x62" + body + bytes((ck_a, ck_b))


def nav_pvt() -> bytes:
    """A 92-byte NAV-PVT payload: 3D fix, gnssFixOK, 11 satellites."""
    payload = bytearray(92)
    payload[20] = 3
    payload[21] = 0x01
    payload[23] = 11
    struct.pack_into("<iiii", payload, 24, 170000001, 521234567, 150000, 120000)
    struct.pack_into("<iii", payload, 48, 1000, -500, 250)
    return bytes(payload)


def main() -> int:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    (out / "nav_pvt").write_bytes(frame(0x01, 0x07, nav_pvt()))
    (out / "ack").write_bytes(frame(0x05, 0x01, bytes((0x06, 0x8A))))
    (out / "nak_then_pvt").write_bytes(frame(0x05, 0x00, bytes((0x06, 0x8A))) + frame(0x01, 0x07, nav_pvt()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
