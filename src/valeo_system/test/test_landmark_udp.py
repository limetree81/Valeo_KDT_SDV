"""landmark_udp: 정본 packet.py 이벤트 포맷(매직 LMK1, 16B) 파싱·격리 단위테스트.

Pi(jetson_link.py)와 byte-identical 공유 규약. lane 패킷과 절대 혼동되지 않음을 확인.
"""

import struct

from valeo_system import packet


def test_event_round_trip_stopline():
    ev = packet.pack_event(7, 4242, packet.EVENT_STOPLINE, packet.CAM_RIGHT, 180)
    assert len(ev) == 16 and packet.is_event(ev)
    d = packet.unpack_event(ev)
    assert d["event"] == "stopline" and d["camera"] == "right"
    assert d["confidence"] == 180 and d["seq"] == 7


def test_event_crosswalk_and_left():
    d = packet.unpack_event(packet.pack_event(1, 0, packet.EVENT_CROSSWALK, packet.CAM_LEFT, 90))
    assert d["event"] == "crosswalk" and d["camera"] == "left"


def test_lane_packet_is_not_an_event():
    # lane 패킷(12/14B)은 매직이 없어 is_event False (포트 분리 + 매직 이중 격리).
    lane12 = struct.pack(packet.PACKET_FMT, 1, 1234, -500, 200, packet.CAM_LEFT)
    lane14 = packet.pack(1, 1234, -500, 200, packet.CAM_LEFT, 350)
    assert not packet.is_event(lane12) and not packet.is_event(lane14)


def test_bad_size_or_magic_rejected():
    assert not packet.is_event(b"\x00" * 16)            # 16B지만 매직 아님
    assert not packet.is_event(b"LMK1" + b"\x00" * 8)   # 매직 맞지만 12B
    assert not packet.is_event(b"")
