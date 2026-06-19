"""Canonical UDP packet format, shared by Pi senders and the Jetson receiver.

Little-endian. **Backward-compatible**: both legacy 12-byte and extended 14-byte
packets are accepted by unpack(); pack() emits the 14-byte form.

  legacy   <IIhBB   (12 B):
    seq uint32 / t_ms uint32 / lane_x_mm int16 / confidence uint8 / camera_id uint8
  extended <IIhBBh  (14 B): 위 + lane_angle_cdeg int16
    lane_angle_cdeg = BEV에서 차선 기울기(atan(line slope)) centi-degree.
      부호·프레임 규약은 수신측이 파라미터로 해석한다(차량 yaw 잔차 보조용).

deploy 순서(중요): 수신측(Jetson)을 먼저 갱신(12·14 둘 다 허용)한 뒤 송신측(Pi)을
14B로 바꾼다. 그래야 전환 중에도 안 깨진다.

--- 랜드마크(정지선/횡단보도) 통과 이벤트 ----------------------------------------
lane_dev 스트림과는 **완전히 분리된** 별도 메시지/포트로 보낸다(기존 lane 패킷 구조·
포트·부호는 절대 건드리지 않는다). 별도 포트(network.event_ports)로 가므로 lane 소켓은
한 바이트도 영향받지 않는다. 이벤트 패킷은 앞 4바이트 매직("LMK1")으로 self-identify
하므로 lane 패킷과 절대 혼동되지 않는다.

  event  <4sIIBBBB  (16 B):
    magic 4s = b"LMK1"
    seq uint32        / 카메라별 이벤트 단조증가(손실 추적)
    t_ms uint32       / 송신 프로세스 기준 ms (lane 패킷과 동일 시계)
    event_type uint8  / 0=unknown, 1=stopline, 2=crosswalk (Jetson이 HD맵 prior로 최종 판정)
    camera_id uint8   / 0=left, 1=right (어느 측면 카메라가 봤는지)
    confidence uint8  / 0..255 통과 판정 신뢰도
    flags uint8       / 예약(현재 0)
"""
import struct

PACKET_FMT = "<IIhBB"            # legacy 12B
PACKET_FMT_EXT = "<IIhBBh"       # extended 14B (+ lane_angle_cdeg)
PACKET_SIZE = struct.calcsize(PACKET_FMT)          # 12
PACKET_SIZE_EXT = struct.calcsize(PACKET_FMT_EXT)  # 14

# --- landmark crossing event (separate stream/port; magic-tagged) ---
EVENT_MAGIC = b"LMK1"
EVENT_FMT = "<4sIIBBBB"
EVENT_SIZE = struct.calcsize(EVENT_FMT)            # 16

EVENT_UNKNOWN = 0
EVENT_STOPLINE = 1
EVENT_CROSSWALK = 2
EVENT_NAME = {EVENT_UNKNOWN: "unknown", EVENT_STOPLINE: "stopline",
              EVENT_CROSSWALK: "crosswalk"}

CAM_LEFT = 0
CAM_RIGHT = 1
CAM_REAR = 2
CAM_NAME = {CAM_LEFT: "left", CAM_RIGHT: "right", CAM_REAR: "rear"}

_I16_MIN, _I16_MAX = -32768, 32767


def _i16(v):
    return max(_I16_MIN, min(_I16_MAX, int(v)))


def pack(seq, t_ms, lane_x_mm, confidence, camera_id, lane_angle_cdeg=0):
    """Build a 14-byte extended packet (lane_angle_cdeg optional, default 0)."""
    return struct.pack(
        PACKET_FMT_EXT,
        int(seq) & 0xFFFFFFFF,
        int(t_ms) & 0xFFFFFFFF,
        _i16(lane_x_mm),
        max(0, min(255, int(confidence))),
        int(camera_id) & 0xFF,
        _i16(lane_angle_cdeg),
    )


def unpack(data):
    """Return dict from a 12B(legacy) or 14B(extended) packet. ValueError on bad size."""
    if len(data) == PACKET_SIZE_EXT:
        seq, t_ms, lane_x_mm, confidence, camera_id, lane_angle_cdeg = \
            struct.unpack(PACKET_FMT_EXT, data)
    elif len(data) == PACKET_SIZE:
        seq, t_ms, lane_x_mm, confidence, camera_id = struct.unpack(PACKET_FMT, data)
        lane_angle_cdeg = 0
    else:
        raise ValueError(
            f"expected {PACKET_SIZE} or {PACKET_SIZE_EXT} bytes, got {len(data)}")
    return {
        "seq": seq,
        "t_ms": t_ms,
        "lane_x_mm": lane_x_mm,
        "confidence": confidence,
        "camera_id": camera_id,
        "camera": CAM_NAME.get(camera_id, f"id{camera_id}"),
        "lane_angle_cdeg": lane_angle_cdeg,
        "lane_angle_deg": lane_angle_cdeg / 100.0,
    }


def pack_event(seq, t_ms, event_type, camera_id, confidence, flags=0):
    """Build a 16-byte landmark crossing event packet (magic-tagged, separate stream)."""
    return struct.pack(
        EVENT_FMT,
        EVENT_MAGIC,
        int(seq) & 0xFFFFFFFF,
        int(t_ms) & 0xFFFFFFFF,
        int(event_type) & 0xFF,
        int(camera_id) & 0xFF,
        max(0, min(255, int(confidence))),
        int(flags) & 0xFF,
    )


def is_event(data):
    """True if the datagram is a landmark event (by size + magic), not a lane packet."""
    return len(data) == EVENT_SIZE and data[:4] == EVENT_MAGIC


def unpack_event(data):
    """Return dict from a 16B event packet. ValueError on bad size/magic."""
    if not is_event(data):
        raise ValueError(
            f"not a landmark event (expected {EVENT_SIZE}B magic {EVENT_MAGIC!r}, "
            f"got {len(data)}B)")
    magic, seq, t_ms, event_type, camera_id, confidence, flags = \
        struct.unpack(EVENT_FMT, data)
    return {
        "seq": seq,
        "t_ms": t_ms,
        "event_type": event_type,
        "event": EVENT_NAME.get(event_type, f"type{event_type}"),
        "camera_id": camera_id,
        "camera": CAM_NAME.get(camera_id, f"id{camera_id}"),
        "confidence": confidence,
        "flags": flags,
    }


if __name__ == "__main__":
    # round-trip self test (both forms)
    p = pack(1, 1234, -500, 200, CAM_LEFT, 350)
    assert len(p) == 14, len(p)
    d = unpack(p)
    assert d["lane_x_mm"] == -500 and d["lane_angle_cdeg"] == 350, d
    legacy = struct.pack(PACKET_FMT, 1, 1234, -500, 200, CAM_LEFT)
    assert unpack(legacy)["lane_angle_cdeg"] == 0
    # event round-trip + isolation from lane packets
    ev = pack_event(7, 4242, EVENT_STOPLINE, CAM_RIGHT, 180)
    assert len(ev) == 16 and is_event(ev)
    de = unpack_event(ev)
    assert de["event"] == "stopline" and de["camera"] == "right" and \
        de["confidence"] == 180 and de["seq"] == 7, de
    assert not is_event(p) and not is_event(legacy)         # lane pkts != events
    try:
        unpack(ev); raise AssertionError("lane unpack must reject a 16B event")
    except ValueError:
        pass
    print("packet.py OK, sizes =", PACKET_SIZE, PACKET_SIZE_EXT, "event =", EVENT_SIZE)
