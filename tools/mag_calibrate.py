#!/usr/bin/env python3
"""QMC5883L 하드아이언 캘리브레이션 헬퍼 (I2C bus 7, addr 0x0D).

차를 제자리에서 천천히 360° 1~2바퀴 돌리는 동안 X/Y 최소·최대를 모아
하드아이언 오프셋을 계산한다. 끝나면 권장 offset 과 헤딩 변환을 출력한다.

사용:
    python3 tools/mag_calibrate.py            # 25초 수집(기본)
    python3 tools/mag_calibrate.py 40         # 40초 수집

수집 중 천천히(8~10초/바퀴) 1~2바퀴 회전. 너무 빠르면 표본이 성김.
"""
import math
import sys
import time

import smbus2

BUS, ADDR = 7, 0x0D
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0


def main():
    bus = smbus2.SMBus(BUS)
    bus.write_byte_data(ADDR, 0x0B, 0x01)   # set/reset period
    bus.write_byte_data(ADDR, 0x09, 0x1D)   # continuous, 200Hz, 8G, OSR512

    minx = miny = 1e9
    maxx = maxy = -1e9
    n = 0
    t0 = time.time()
    last = 0
    while time.time() - t0 < DUR:
        time.sleep(0.02)
        d = bus.read_i2c_block_data(ADDR, 0x00, 6)
        x = d[0] | (d[1] << 8)
        y = d[2] | (d[3] << 8)
        if x > 32767:
            x -= 65536
        if y > 32767:
            y -= 65536
        minx, maxx = min(minx, x), max(maxx, x)
        miny, maxy = min(miny, y), max(maxy, y)
        n += 1
        el = time.time() - t0
        if el - last >= 1.0:
            last = el
            print("\r수집 %2.0fs  표본=%d  X[%6d,%6d] Y[%6d,%6d]"
                  % (el, n, minx, maxx, miny, maxy), end="")
    print()

    ox = (maxx + minx) / 2.0
    oy = (maxy + miny) / 2.0
    rx = (maxx - minx) / 2.0
    ry = (maxy - miny) / 2.0
    print("\n=== 결과 ===")
    print("권장 하드아이언 오프셋:  x_offset=%.1f  y_offset=%.1f" % (ox, oy))
    print("원 반지름(스케일):       rx=%.1f  ry=%.1f  (비율 %.2f, 1.0에 가까울수록 좋음)"
          % (rx, ry, (ry / rx if rx else 0)))
    print("표본 수:", n, "(적으면 더 천천히 돌려 재실행)")

    # 보정 후 현재 헤딩(여러 변환) — 폰 나침반과 비교용
    d = bus.read_i2c_block_data(ADDR, 0x00, 6)
    x = d[0] | (d[1] << 8)
    y = d[2] | (d[3] << 8)
    if x > 32767:
        x -= 65536
    if y > 32767:
        y -= 65536
    cx, cy = x - ox, y - oy

    def h(a, b):
        return (math.degrees(math.atan2(a, b)) + 360) % 360
    print("\n현재 차 방향 헤딩(보정 적용) — 폰 나침반 값과 맞는 변환을 고르세요:")
    print("  atan2(-Y,-X): %5.1f°   atan2(Y,X): %5.1f°" % (h(-cy, -cx), h(cy, cx)))
    print("  atan2(-X,-Y): %5.1f°   atan2(X,Y): %5.1f°" % (h(-cx, -cy), h(cx, cy)))


if __name__ == "__main__":
    main()
