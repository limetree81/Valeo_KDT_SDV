"""Canonical UDP packet format, shared by senders and the receiver.

Little-endian, 12 bytes:  <IIhBB
    seq         uint32   per-camera, monotonically increasing
    t_ms        uint32   ms since process start
    lane_x_mm   int16    lateral lane offset from vehicle center (+right, -left)
    confidence  uint8    0..255 (0 = no lane / no detection)
    camera_id   uint8    0=left, 1=right, 2=rear

The Jetson side MUST use this exact layout.
"""
import struct

PACKET_FMT = "<IIhBB"
PACKET_SIZE = struct.calcsize(PACKET_FMT)  # == 12

CAM_LEFT = 0
CAM_RIGHT = 1
CAM_REAR = 2
CAM_NAME = {CAM_LEFT: "left", CAM_RIGHT: "right", CAM_REAR: "rear"}

# int16 range guard for lane_x_mm
_I16_MIN, _I16_MAX = -32768, 32767


def pack(seq, t_ms, lane_x_mm, confidence, camera_id):
    """Build a 12-byte packet. Values are clamped to their field ranges."""
    seq = int(seq) & 0xFFFFFFFF
    t_ms = int(t_ms) & 0xFFFFFFFF
    lane_x_mm = max(_I16_MIN, min(_I16_MAX, int(lane_x_mm)))
    confidence = max(0, min(255, int(confidence)))
    camera_id = int(camera_id) & 0xFF
    return struct.pack(PACKET_FMT, seq, t_ms, lane_x_mm, confidence, camera_id)


def unpack(data):
    """Return dict from a 12-byte packet, or raise ValueError on bad size."""
    if len(data) != PACKET_SIZE:
        raise ValueError(f"expected {PACKET_SIZE} bytes, got {len(data)}")
    seq, t_ms, lane_x_mm, confidence, camera_id = struct.unpack(PACKET_FMT, data)
    return {
        "seq": seq,
        "t_ms": t_ms,
        "lane_x_mm": lane_x_mm,
        "confidence": confidence,
        "camera_id": camera_id,
        "camera": CAM_NAME.get(camera_id, f"id{camera_id}"),
    }


if __name__ == "__main__":
    # round-trip self test
    p = pack(1, 1234, -500, 200, CAM_LEFT)
    assert len(p) == 12, len(p)
    assert unpack(p)["lane_x_mm"] == -500
    print("packet.py OK, size =", PACKET_SIZE)
